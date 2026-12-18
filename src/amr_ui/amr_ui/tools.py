import subprocess

processes = {}

def run_in_terminal(command):
    return subprocess.Popen([
        "xterm",
        "-hold",
        "-e",
        f"bash -c '{command}'"
    ])

def toggle_process(name, command, kill_keyword, is_running):
    if not is_running:
        processes[name] = run_in_terminal(command)
        return True
    else:
        subprocess.Popen(["pkill", "-f", kill_keyword])
        processes[name] = None
        return False