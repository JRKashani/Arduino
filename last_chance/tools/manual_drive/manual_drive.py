"""Drive the robot from the keyboard while recording every sensor update.

Run from the last_chance folder (see docs/manual-drive.md):
  .venv\\Scripts\\python.exe -u tools\\manual_drive\\manual_drive.py record --port COM7
  .venv\\Scripts\\python.exe -u tools\\manual_drive\\manual_drive.py auto --port COM7
  .venv\\Scripts\\python.exe tools\\manual_drive\\manual_drive.py summarize manual_sessions\\<session> ...
"""
import argparse
import sys
from datetime import datetime, timezone
from pathlib import Path

DEFAULT_ROOT = "manual_sessions"
AUTO_ROOT = "auto_sessions"


def run_session(args, make_recorder, expected, help_text, prompt):
    import serial
    from keyboard import read_keys
    from link import Link, fields_warning
    from session import Session, new_session_dir, utc_now

    session = Session(new_session_dir(args.root))
    print(f"Session: {session.path}")
    print("Place the robot FLAT and STILL: connecting resets the board and zeroes the IMU.")
    try:
        with serial.Serial(args.port, 115200, timeout=0) as port:
            link = Link(port, session)
            version, config, fields, boot = link.connect()
            session.write_metadata({"started_utc": utc_now(), "port": args.port, "note": args.note,
                                    "firmware": version, "config": config, "fields": fields,
                                    "boot_lines": boot})
            session.open_samples(fields)
            for line in boot:
                print("robot:", line)
            warning = fields_warning(fields, expected)
            if warning:
                print("WARNING:", warning)
            print(help_text)
            print("\n" + prompt)
            make_recorder(link, session, fields, read_keys).loop()
    finally:
        session.close()
    print(f"Saved: {session.path}")


def record(args):
    from protocol import EXPECTED_FIELDS
    from recorder import Recorder
    from teleop import HELP
    run_session(args, Recorder, EXPECTED_FIELDS, HELP,
                "Run 1. Press 1 when the robot is in segment 1.")


def auto(args):
    from auto_drive import HELP, AutoRecorder
    from protocol import AUTO_FIELDS
    run_session(args, AutoRecorder, AUTO_FIELDS, HELP,
                "Press 1, 2 or 3 to start that stage. Space stops.")


def output_dir(args):
    if args.output:
        return Path(args.output)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return Path(args.sessions[0]) / "analysis" / stamp


def summarize(args):
    from summary import print_table, write_summaries
    out = output_dir(args)
    print_table(write_summaries(args.sessions, out, args.full_only))
    print(f"\nWritten: {out}")


def plot(args):
    from plot_runs import plot_sessions
    for path in plot_sessions(args.sessions, output_dir(args), args.full_only):
        print("Written:", path)


def ports(_args):
    from serial.tools import list_ports
    for port in list_ports.comports():
        print(f"{port.device}: {port.description}")


def parser():
    p = argparse.ArgumentParser(description="Manual drive logger")
    sub = p.add_subparsers(dest="command", required=True)
    sub.add_parser("ports", help="List serial ports").set_defaults(func=ports)
    for name, func, root, text in (
            ("record", record, DEFAULT_ROOT, "Drive with the keyboard and record"),
            ("auto", auto, AUTO_ROOT, "Run stages with keyboard overrides and record")):
        rec = sub.add_parser(name, help=text)
        rec.add_argument("--port", required=True, help="Mega serial port, e.g. COM7")
        rec.add_argument("--note", default="", help="Free text saved with the session (track layout etc.)")
        rec.add_argument("--root", default=root, help="Folder for new sessions")
        rec.set_defaults(func=func)
    for name, func, text in (("summarize", summarize, "Per-segment expected values (CSV)"),
                             ("plot", plot, "One PNG per run")):
        cmd = sub.add_parser(name, help=text)
        cmd.add_argument("sessions", nargs="+", help="Session folders (combined)")
        cmd.add_argument("--output", help="Output folder (default: <first session>/analysis/<UTC>)")
        cmd.add_argument("--full-only", action="store_true",
                         help="Use only runs that went through segments 1..5 in order")
        cmd.set_defaults(func=func)
    return p


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        args.func(args)
    except KeyboardInterrupt:
        print("\nStopped. Recorded data is kept.", file=sys.stderr)
        return 130
    except (OSError, ValueError, RuntimeError, ImportError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
