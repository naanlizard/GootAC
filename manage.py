#!/usr/bin/env python3
import click
import http.client
import shlex
import subprocess
import time
import re
import serial.tools.list_ports
import os
import urllib.request

from zeroconf import Zeroconf, ServiceBrowser

from git_commit import git_commit

# --- GLOBAL CONFIGURATION ---
# These variables control how manage.py filters and identifies devices
DISCOVERY_PROJECT_NAME = "GootAC"         # Must match 'project' TXT record in firmware
HOSTNAME_PREFIX = "GootAC-"              # Must match the hostname derivation in src/main.cpp
DISCOVERY_TIMEOUT = 20                   # How long to listen for mDNS (seconds)
MDNS_SERVICE_TYPE = "_arduino._tcp.local." # Primary mDNS service to browse

# Checks after an update (seconds)
HTTP_TIMEOUT = 10
POLL_EVERY = 10
WELL_WITHIN = 180                        # Time to come back after the flash
WATCH_FOR = 300                          # Then no further restart for this long
UPDATE_LOG_DIR = "update-logs"           # Must stay git-ignored: a unit's log names the Wi-Fi network
# The last firmware that does not report its commit
LAST_COMMIT_WITHOUT_LABEL, ITS_VERSION = "2658501", "1.48"


# TXT Record Keys (must match src/main.cpp)
KEY_PROJECT = "project"
KEY_VERSION = "version"
KEY_UPTIME  = "uptime"
KEY_RSSI    = "rssi"

class GootACDiscovery:
    def __init__(self, filter_project=DISCOVERY_PROJECT_NAME):
        self.devices = []
        self.zeroconf = Zeroconf()
        self.filter_project = filter_project

    def add_service(self, zeroconf, type, name):
        # Request full info with a 3s timeout to ensure TXT records are fetched
        info = zeroconf.get_service_info(type, name, timeout=3000)
        if info:
            ip = ".".join(map(str, info.addresses[0]))
            device_name = name.split(".")[0]

            # Map binary mDNS properties to strings
            properties = {k.decode('utf-8'): v.decode('utf-8') if v else ""
                          for k, v in info.properties.items()}

            # Filter: Is this our project?
            project_id = properties.get(KEY_PROJECT, 'Unknown')

            # Keep only if it explicitly identifies as our project OR name contains project name
            if project_id == self.filter_project or self.filter_project in device_name:
                # Avoid duplicates
                if not any(d['address'] == ip for d in self.devices):
                    self.devices.append({
                        "type": "Network",
                        "name": device_name,
                        "address": ip,
                        "version": properties.get(KEY_VERSION, "?.?.?"),
                        "uptime": properties.get(KEY_UPTIME, "N/A"),
                        "rssi": properties.get(KEY_RSSI, "N/A")
                    })

    def update_service(self, zeroconf, type, name):
        pass

    def remove_service(self, zeroconf, type, name):
        pass

    def scan(self, timeout=DISCOVERY_TIMEOUT):
        """Unified scan for both Network (mDNS) and Serial (USB)"""
        # 1. Network Scan
        browser = ServiceBrowser(self.zeroconf, MDNS_SERVICE_TYPE, self)
        time.sleep(timeout)
        self.zeroconf.close()

        # 2. Serial Scan
        ports = serial.tools.list_ports.comports()
        for port in ports:
            # Common ESP8266 USB-to-Serial descriptors
            description = port.description or ""
            is_usb = any(desc.lower() in description.lower() for desc in ["CP2102", "CH340", "USB Serial", "USB-Serial"])
            is_mac_usb = "usbserial" in port.device.lower() or "wchusbserial" in port.device.lower()

            if is_usb or is_mac_usb:
                self.devices.append({
                    "type": "USB/Serial",
                    "name": port.description,
                    "address": port.device,
                    "version": "Local",
                    "uptime": "-",
                    "rssi": "-"
                })

    def get_devices(self):
        return sorted(self.devices, key=lambda d: (d['type'], d['name']))

def get_config_details():
    """Extract FW_VERSION from src/version.h and DEVICE_NAME from src/config.h"""
    details = {"version": "0.0.0", "device_name": "GootAC"}
    for key, path, define in [("version", "src/version.h", "FW_VERSION"),
                              ("device_name", "src/config.h", "DEVICE_NAME")]:
        try:
            with open(path, "r") as f:
                match = re.search(rf'#define\s+{define}\s+"([^"]+)"', f.read())
                if match: details[key] = match.group(1)
        except OSError:
            pass
    return details

def has_placeholder_wifi():
    """True while src/config.h still has the Wi-Fi settings of the example"""
    with open("src/config.h", "r") as f:
        content = f.read()
    return 'YOUR_SSID' in content or 'YOUR_PASSWORD' in content

def update_config_device_name(new_name):
    """Overwrite DEVICE_NAME in src/config.h"""
    try:
        if os.path.exists("src/config.h"):
            with open("src/config.h", "r") as f:
                content = f.read()

            content = re.sub(r'(#define\s+DEVICE_NAME\s+")[^"]+(")', rf'\1{new_name}\2', content)

            with open("src/config.h", "w") as f:
                f.write(content)
            return True
    except Exception as e:
        click.echo(f"[!] Error updating config.h: {e}")
    return False

def hostname_to_device_name(hostname):
    """Extract DEVICE_NAME from a hostname like 'GootAC-Bedroom' -> 'Bedroom'"""
    if hostname.startswith(HOSTNAME_PREFIX):
        return hostname[len(HOSTNAME_PREFIX):]
    return hostname

def parse_version(v_str):
    """Simple semver parser for comparison"""
    try:
        return [int(x) for x in re.findall(r'\d+', v_str)]
    except:
        return [0, 0, 0]

def run_pio_command(command, port=None):
    """Executes a PlatformIO command. Returns True on success."""
    # Always specify the environment for consistency
    full_cmd = ["pio", "run", "-s", "-e", "d1_mini", "-t"] + command
    if port:
        full_cmd += ["--upload-port", port]

    click.echo(f"[*] Executing: {' '.join(full_cmd)}")
    try:
        subprocess.run(full_cmd, check=True)
        return True
    except subprocess.CalledProcessError:
        click.echo("[!] Command failed!")
        return False

def get_device_mac(port):
    """Execute esptool to read MAC address from device"""
    cmd = ["pio", "pkg", "exec", "-p", "tool-esptoolpy", "--", "esptool.py", "--port", port, "read_mac"]
    click.echo(f"[*] Reading hardware MAC address from {port}...")
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, check=True)
        # Find MAC: b4:e6:2d:2a:29:9f
        match = re.search(r'MAC:\s+([a-fA-F0-9:]+)', result.stdout)
        if match:
            mac_str = match.group(1).replace(':', '').upper()
            return mac_str[-6:] # Last 6 hex digits
    except Exception as e:
        click.echo(f"[!] Warning: Could not read MAC address: {e}")
    return "XXXXXX"

def display_devices_table(devices, title="Discovered Devices", target_version=None):
    if not devices:
        click.echo("[!] No devices found.")
        return False

    config = get_config_details()
    target_version = target_version or config["version"]

    click.echo(f"\n{title}:")
    # Table Header
    header = f"{'#':<3} {'Type':<12} {'Name/Host':<20} {'Address':<15} {'Ver':<8} {'Uptime':<8} {'RSSI':<6}"
    click.echo(header)
    click.echo("-" * len(header))

    for i, dev in enumerate(devices, 1):
        # Pad the raw version first, style after, so ANSI codes don't break alignment
        ver = "-" if dev['type'] == "USB/Serial" else dev['version']
        ver_str = f"{ver:<8}"
        if (dev['type'] != "USB/Serial" and target_version and ver != "?.?.?"
                and parse_version(ver) < parse_version(target_version)):
            ver_str = click.style(ver_str, fg='red', bold=True)

        click.echo(f"{i:<3} {dev['type']:<12} {dev['name'][:20]:<20} "
                   f"{dev['address']:<15} {ver_str} {dev['uptime']:<8} {dev['rssi']:<6}")

    click.echo("")
    return True

def discover_all_devices(timeout=DISCOVERY_TIMEOUT):
    """Unified discovery logic used by different commands"""
    discovery = GootACDiscovery()
    discovery.scan(timeout)
    return discovery.get_devices()

def http_get(address, path):
    """Body of a page of the unit, or None if it does not answer"""
    try:
        with urllib.request.urlopen(f"http://{address}{path}", timeout=HTTP_TIMEOUT) as response:
            return response.read().decode("utf-8", "replace")
    except (OSError, http.client.HTTPException):
        return None

def read_metrics(address):
    """What the update checks need from /metrics, or None if no GootAC unit answers"""
    asked_at = time.monotonic()
    body = http_get(address, "/metrics")
    info = re.search(r'^gootac_info\{(.*)\} 1$', body or "", re.MULTILINE)
    if not info:
        return None
    labels = dict(re.findall(r'(\w+)="([^"]*)"', info.group(1)))
    values = dict(re.findall(r'^(\w+) (\S+)$', body, re.MULTILINE))
    uptime = int(values["gootac_uptime_seconds"])
    return {
        "body": body,
        "version": labels["version"],
        "commit": labels.get("commit"),
        "room": labels["device"],
        # The boot was between these two: uptime is in whole seconds and the answer
        # can be slow. One more second allows for clock drift.
        "boot_earliest": asked_at - uptime - 2,
        "boot_latest": time.monotonic() - uptime,
        "ac_connected": values["gootac_ac_connected"] == "1",
        "paired": values["gootac_homekit_paired"] == "1",
        "clients": int(values["gootac_homekit_clients"]),
        "heap": values["gootac_free_heap_bytes"],
    }

def unit_problem(now, room, version, commit, flashed_at):
    """What is wrong with a unit after the flash, or None"""
    if now is None:
        return "it does not answer"
    checks = [
        (now["boot_earliest"] > flashed_at, "it has not restarted"),
        (now["version"] == version, f"it runs version {now['version']}, not {version}"),
        (now["commit"] == commit, f"it runs commit {now['commit']}, not {commit}"),
        (now["room"] == room, f"it calls itself {now['room']}, not {room}"),
        (now["ac_connected"], "it has no connection to the AC"),
        (now["paired"], "it is not paired with Apple Home"),
    ]
    return ", ".join(text for ok, text in checks if not ok) or None

def watch_unit(address, room, version, commit, flashed_at):
    """Wait until the unit is well, then see that it does not restart. Returns (metrics, problem)"""
    def wait_until_well(seconds):
        deadline = time.monotonic() + seconds
        while True:
            now = read_metrics(address)
            problem = unit_problem(now, room, version, commit, flashed_at)
            if not problem or time.monotonic() >= deadline:
                return now, problem
            time.sleep(POLL_EVERY)

    click.echo(f"[*] Waiting up to {WELL_WITHIN // 60} minutes for {room} to come back...")
    first, problem = wait_until_well(WELL_WITHIN)
    if problem:
        return first, problem
    click.echo(f"[*] {room} is back. Checking again in {WATCH_FOR // 60} minutes...")
    time.sleep(WATCH_FOR)
    now, problem = wait_until_well(3 * POLL_EVERY)
    if now and now["boot_earliest"] > first["boot_latest"]:
        problem = "it restarted again"
    return now, problem

def flash_unit(address, room):
    """Build for this room and upload. Returns (time before the upload, success)"""
    original_name = get_config_details()["device_name"]
    try:
        if room != original_name:
            click.echo(f"[*] Temporarily setting DEVICE_NAME to: {room}")
            if not update_config_device_name(room):
                raise click.ClickException("src/config.h could not be changed. Nothing was flashed.")
        click.echo("[*] Performing clean build...")
        run_pio_command(["clean"])
        if not run_pio_command(["buildprog"]):
            raise click.ClickException(f"The build for {room} failed. This unit was not flashed.")
        flashed_at = time.monotonic()
        return flashed_at, run_pio_command(["upload"], port=address)
    finally:
        if room != original_name:
            click.echo(f"[*] Restoring DEVICE_NAME to: {original_name}")
            update_config_device_name(original_name)

def stop_update(address, room, before, reason):
    """Save what the unit says, print the way back, and end the whole run"""
    folder = os.path.join(UPDATE_LOG_DIR, time.strftime("%Y%m%d-%H%M%S-") + re.sub(r'\W', '-', room))
    os.makedirs(folder)
    pages = {"metrics-before.txt": before["body"],
             "metrics-after.txt": http_get(address, "/metrics"),
             "log.txt": http_get(address, "/log")}
    for filename, text in pages.items():
        if text is None:
            click.echo(f"[!] No {filename}: the unit does not answer.")
        else:
            with open(os.path.join(folder, filename), "w") as f:
                f.write(text)
    click.echo(f"[*] Saved in {folder}/")

    config = ["#undef DEVICE_NAME", f'#define DEVICE_NAME "{room}"']
    if before["commit"]:
        commit = before["commit"].removesuffix("-dirty")
        if commit != before["commit"]:
            click.echo("[!] The old firmware also had uncommitted changes. They are not in this commit.")
    else:
        commit = LAST_COMMIT_WITHOUT_LABEL
        config.append(f'#define FW_VERSION "{ITS_VERSION}"')
        click.echo(f"[!] The old firmware is version {before['version']} and did not report its commit.")
        click.echo(f"[!] The commands below flash {commit}, version {ITS_VERSION}, the last one without that report.")
    checkout = f"../GootAC-{commit}"
    click.echo(f"[*] To flash the previous firmware on {room}:")
    click.echo(f"    git worktree add --detach {checkout} {commit}")
    click.echo(f"    {{ cat src/config.h; printf '\\n%s\\n' {shlex.join(config)}; }} > {checkout}/src/config.h")
    click.echo(f"    pio run -d {checkout} -e d1_mini -t upload --upload-port {address}")
    raise click.ClickException(f"Stopped at {room}: {reason}. No other unit was touched after it.")

def update_unit(address, room, version, commit):
    """Check, flash and watch one unit. Returns its metrics from before"""
    before = read_metrics(address)
    if before is None:
        raise click.ClickException(f"No GootAC unit answers at {address}. {room} was not flashed.")
    if before["room"] != room:
        raise click.ClickException(f"The unit at {address} calls itself {before['room']}, not {room}. It was not flashed.")
    if not before["ac_connected"]:
        raise click.ClickException(f"{room} has no connection to its AC already before the update. It was not flashed.")
    if not before["paired"]:
        raise click.ClickException(f"{room} is not paired with Apple Home. Pair it first. It was not flashed.")

    flashed_at, uploaded = flash_unit(address, room)
    if uploaded:
        after, problem = watch_unit(address, room, version, commit, flashed_at)
    else:
        after, problem = read_metrics(address), "the upload failed"
    if after:
        click.echo(f"[*] {room}: free heap {before['heap']} -> {after['heap']} bytes, "
                   f"HomeKit clients {before['clients']} -> {after['clients']}")
    if problem:
        stop_update(address, room, before, problem)
    if before["clients"] and not after["clients"]:
        click.echo(f"[!] Apple Home was connected to {room} before the update and is not now.")
        if not click.confirm(f"[?] Does {room} work in Apple Home?", default=False):
            stop_update(address, room, before, "Apple Home is not connected")
    click.echo(click.style(f"[+] {room} runs {version} ({commit})", fg='green', bold=True))
    return before

@click.group()
def cli():
    """GootAC - Mitsubishi HomeKit Controller Management Utility"""
    pass

@cli.command()
@click.option('--timeout', default=DISCOVERY_TIMEOUT, help='Discovery timeout in seconds')
def list(timeout):
    """List discovered GootAC devices with full diagnostics"""
    click.echo(f"[*] Searching for {DISCOVERY_PROJECT_NAME} devices for {timeout}s...")
    devices = discover_all_devices(timeout)
    display_devices_table(devices, title="Network & Serial Devices")

@cli.command()
@click.option('--all', is_flag=True, help='Update all devices found on the network (needs --first)')
@click.option('--first', metavar='ROOM', help='The unit to update, and try in Apple Home, before the others')
@click.option('--ip', help='Update a specific device by IP address')
@click.option('--name', help='Override device name for this update (best used with --ip)')
@click.option('--timeout', default=DISCOVERY_TIMEOUT, help='Discovery timeout in seconds')
def update(all, first, ip, name, timeout):
    """Update firmware on selected or all devices (retains flash/pairings)"""
    if all and not first:
        raise click.UsageError("--all needs --first ROOM, the unit you can try in Apple Home before the others follow.")
    if not os.path.exists("src/config.h") or has_placeholder_wifi():
        raise click.ClickException("src/config.h is missing or has no real Wi-Fi settings. "
                                   "A unit with this firmware would never come back. Nothing was flashed.")
    target_version = get_config_details()["version"]
    commit = git_commit()
    if not commit:
        raise click.ClickException("git does not know the commit of this folder, so an update could not be checked. "
                                   "Nothing was flashed.")

    selected_devices = []

    # 1. Fast-path: Explicit Target
    if ip and name:
        click.echo(f"[*] IP and Name provided. Skipping mDNS discovery.")
        selected_devices = [{"name": name, "address": ip, "version": "Unknown", "type": "Forced"}]
    else:
        # 2. Normal Path: Discovery
        click.echo(f"[*] Searching for {DISCOVERY_PROJECT_NAME} devices for {timeout}s...")
        devices = [d for d in discover_all_devices(timeout) if d['type'] == "Network"]

        if not devices:
            if ip:
                click.echo("[*] Tip: Provide --name with --ip to force an update without discovery.")
            raise click.ClickException("No network devices found. Nothing was flashed.")

        if ip:
            selected_devices = [d for d in devices if d['address'] == ip]
            if not selected_devices:
                click.echo("[*] Tip: Provide --name with --ip to force an update without discovery.")
                raise click.ClickException(f"Could not find device with IP {ip} in mDNS discovery. Nothing was flashed.")
            click.echo(f"[*] Targeting specific device: {selected_devices[0]['name']} ({ip})")
        else:
            # Show full table for interactive selection
            display_devices_table(devices, title="Current Network State", target_version=target_version)

            selected_devices = []
            outdated = [d for d in devices if d['version'] != "?.?.?" and parse_version(d['version']) < parse_version(target_version)]

            if all:
                selected_devices = devices
            elif outdated:
                if click.confirm(f"[?] Detected {len(outdated)} outdated device(s). Update them to v{target_version} now?", default=True):
                    selected_devices = outdated

            if not selected_devices:
                selection = click.prompt("Enter numbers (e.g. 1,2,3), 'all', or 'q' to quit", default="all")
                if selection.lower() == 'q':
                    click.echo("[*] Aborted.")
                    return
                elif selection.lower() == 'all':
                    selected_devices = devices
                else:
                    try:
                        indices = [int(idx.strip()) - 1 for idx in selection.replace(',', ' ').split()]
                        selected_devices = [devices[idx] for idx in indices]
                    except (ValueError, IndexError):
                        click.echo("[!] Invalid selection.")
                        return

    if first:
        selected_devices = sorted(selected_devices, key=lambda d: hostname_to_device_name(d['name']) != first)
        if hostname_to_device_name(selected_devices[0]['name']) != first:
            raise click.ClickException(f"No unit called {first} was found. Nothing was flashed.")

    for dev in selected_devices:
        # Derive DEVICE_NAME from mDNS hostname (e.g., "GootAC-Bedroom" -> "Bedroom")
        room = name if (name and len(selected_devices) == 1) else hostname_to_device_name(dev['name'])
        click.echo(f"\n[>] Updating {room} @ {dev['address']}...")
        before = update_unit(dev['address'], room, target_version, commit)

        if dev is selected_devices[0] and len(selected_devices) > 1:
            click.echo(f"\n[?] {room} is the first unit. Operate this room in Apple Home now.")
            others = ", ".join(hostname_to_device_name(d['name']) for d in selected_devices[1:])
            if not click.confirm(f"[?] Did it work, and should the other units follow ({others})?", default=False):
                stop_update(dev['address'], room, before, "you did not confirm the first unit")


@cli.command()
@click.option('--port', help='Specific USB/Serial port to use')
@click.option('--no-erase', is_flag=True, help='Skip erasing flash before install')
def install(port, no_erase):
    """Initial setup for NEW ESP8266 devices (WIPES flash/pairings)"""
    # 1. Config Check
    if not os.path.exists("src/config.h"):
        click.echo("[!] Error: 'src/config.h' not found!")
        click.echo("[!] Copy 'src/config.h.example' to 'src/config.h' and edit it first.")
        return

    if has_placeholder_wifi():
        click.echo(click.style("\n[!] Warning: Defaults detected in src/config.h!", fg='yellow', bold=True))
        if not click.confirm("[?] Are you sure you've entered your real WiFi credentials?", default=False):
            click.echo("[!] Aborted. Update your config and try again.")
            return

    # 2. Selection
    target_port = port
    target_name = "Specified Port"
    if not target_port:
        # Search for Serial devices (short timeout since it's local)
        devices = [d for d in discover_all_devices(timeout=2) if d['type'] == "USB/Serial"]

        if not devices:
            click.echo("[!] No Serial devices detected. Check connection or specify port with --port.")
            return

        click.echo("\nSelect device for INITIAL INSTALL (USB/Serial):")
        for i, dev in enumerate(devices, 1):
            click.echo(f"[{i}] {dev['name']} ({dev['address']})")

        idx = click.prompt("\nEnter number (or 'q' to quit)", default="1")
        if idx.lower() == 'q':
            return

        try:
            target_device = devices[int(idx)-1]
            target_port = target_device['address']
            target_name = target_device['name']
        except (ValueError, IndexError):
            click.echo("[!] Invalid selection.")
            return

    # 3. Naming Prompt
    mac_bits = get_device_mac(target_port)
    default_device_name = mac_bits
    click.echo(f"\n[*] Device MAC suffix: {mac_bits}")
    target_device_name = click.prompt("Enter device name (e.g., Bedroom, Suite)", default=default_device_name)

    # 4. Confirmation
    derived_hostname = f"{HOSTNAME_PREFIX}{target_device_name}"
    derived_accessory = f"{target_device_name} AC"
    click.echo(click.style("\n" + "="*40, fg='red'))
    click.echo(click.style("DANGER: FULL DEVICE WIPE", fg='red', bold=True))
    click.echo(f"Port:      {target_port}")
    click.echo(f"Name:      {target_device_name}")
    click.echo(f"Hostname:  {derived_hostname}")
    click.echo(f"Accessory: {derived_accessory}")
    click.echo(click.style("="*40, fg='red'))
    click.echo("[!] This will ERASE all HomeKit pairings and WiFi configuration.")
    click.echo("[!] This is required for new devices or to perform a full factory reset.")

    if not click.confirm("\n[?] Are you sure you want to proceed with a full wipe and install?", default=False):
        click.echo("[!] Aborted.")
        return

    # 5. Execution
    original_config = get_config_details()
    original_device_name = original_config["device_name"]
    should_restore = False

    try:
        if target_device_name != original_device_name:
            click.echo(f"[*] Temporarily setting DEVICE_NAME to: {target_device_name}")
            if update_config_device_name(target_device_name):
                should_restore = True

        click.echo(f"\n[*] Starting install process on {target_port}...")

        # Erase flash is recommended for first install to clear old WiFi/HomeKit info
        if not no_erase:
            click.echo("[*] Erasing old flash data...")
            if not run_pio_command(["erase"], port=target_port):
                click.echo("[!] Erase failed! Trying to flash anyway...")

        click.echo("[*] Compiling and uploading GootAC firmware...")
        if run_pio_command(["upload"], port=target_port):
            click.echo(click.style("\n[+] Success! GootAC was installed over Serial.", fg='green', bold=True))
            click.echo("[*] The device has been factory reset and is ready for HomeKit pairing.")
            click.echo("[*] Tip: Use './manage.py list' to find its new IP address once it joins WiFi.")
        else:
            click.echo(click.style("\n[!] Install failed.", fg='red', bold=True))

    finally:
        if should_restore:
            click.echo(f"[*] Restoring DEVICE_NAME to: {original_device_name}")
            update_config_device_name(original_device_name)

@cli.command()
@click.option('--port', help='Specific serial port to debug')
def debug_usb(port):
    """View detailed hardware info for USB/Serial devices"""
    ports = serial.tools.list_ports.comports()
    target_ports = [p for p in ports if p.device == port] if port else ports

    if not target_ports:
        click.echo("[!] No devices found.")
        return

    for p in target_ports:
        click.echo(f"\n[ Port: {p.device} ]")
        click.echo(f"  Description:  {p.description}")
        click.echo(f"  Manufacturer: {getattr(p, 'manufacturer', 'N/A')}")
        click.echo(f"  HWID:         {p.hwid}")
        click.echo(f"  VID:PID:      {p.vid:04X}:{p.pid:04X}" if p.vid else "  VID:PID:      N/A")
        click.echo(f"  Serial Number:{p.serial_number or 'N/A'}")
        click.echo(f"  Location:     {p.location or 'N/A'}")
        click.echo("-" * 40)

@cli.command()
@click.option('--port', help='Specific serial port to monitor')
def monitor(port):
    """Open the Serial Monitor for debugging"""
    target_port = port
    if not target_port:
        devices = [d for d in discover_all_devices(timeout=2) if d['type'] == "USB/Serial"]

        if not devices:
            click.echo("[!] No Serial devices found to monitor.")
            return

        if len(devices) == 1:
            target_port = devices[0]['address']
        else:
            for i, dev in enumerate(devices, 1):
                click.echo(f"[{i}] {dev['name']} ({dev['address']})")
            idx = click.prompt("\nEnter number to monitor", type=int)
            target_port = devices[idx-1]['address']

    run_pio_command(["monitor"], port=target_port)



if __name__ == "__main__":
    cli()
