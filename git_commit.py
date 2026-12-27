"""The commit of this checkout: manage.py expects it, the build puts it into /metrics."""
import subprocess


def git_commit():
    """Short commit, with -dirty for uncommitted changes, or None without git"""
    try:
        return subprocess.run(
            ["git", "describe", "--always", "--dirty", "--abbrev=12", "--exclude=*"],
            capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


if __name__ == "__main__":
    print(f"'-DGIT_COMMIT=\"{git_commit() or 'unknown'}\"'")
