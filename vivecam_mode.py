#!/usr/bin/env python3
"""Switch the HTC Vive between vivecam and SteamVR, without breaking either.

    python vivecam_mode.py status            who can use the headset now, and why
    python vivecam_mode.py vivecam           leave the headset in vivecam mode
    python vivecam_mode.py vivecam --close-steamvr   same, closing SteamVR first
    python vivecam_mode.py steamvr           give the headset back to SteamVR
    python vivecam_mode.py steamvr --start   same, and leave SteamVR running

vive_cam does the switch by itself (off at the start, on again at the end);
this script is for staying in one mode, for checking, and for putting things
right after vive_cam was stopped abruptly.

Why there are two modes (Windows): SteamVR drives the headset in "Direct
Display Mode": the graphics driver hides the headset from the desktop and
only SteamVR draws on it. vive_cam, like any program that is not SteamVR,
can only draw on a monitor of the desktop. So:

    SteamVR mode   Direct Display Mode on (SteamVR's default). vive_cam
                   cannot find the headset.
    vivecam mode   Direct Display Mode off: the headset is a monitor of the
                   desktop, and vive_cam covers it with its image.

The switch is made by SteamVR itself, through the URL its own settings button
uses (see steamvr_direct.py): this script never edits SteamVR's files or the
graphics driver.

vive_cam never runs at the same time as SteamVR: it refuses to start while
SteamVR runs, and stops by itself if SteamVR starts.

On Linux, nothing needs switching: vive_cam leases the headset's output from
Xorg and gives it back when it stops. Just do not run both at once.
"""

import argparse
import os
import subprocess
import sys
import time

import vive_hid
import vive_platform
from vive_hid import ViveError
from vive_platform import WINDOWS

STEAMVR_APP = "steam://rungameid/250820"


def headset_state():
    """Return (HID present, Vive monitor or None, SteamVR processes)."""
    present = vive_hid.find_mainboard() is not None
    monitor = None
    if WINDOWS:
        import vive_display_win
        monitor = vive_display_win.find_vive()
    return present, monitor, vive_platform.steamvr_running()


def describe(present, monitor, steamvr):
    lines = [f"SteamVR:        {'running (' + ', '.join(steamvr) + ')' if steamvr else 'not running'}",
             f"Headset (USB):  {'connected' if present else 'not found'}"]
    if WINDOWS:
        import steamvr_direct
        enabled = steamvr_direct.is_enabled()
        mode = {True: "on (SteamVR mode)", False: "off (vivecam mode)", None: "unknown"}[enabled]
        if steamvr_direct.MARKER.exists():
            mode += ", turned off by a vive_cam that did not finish"
        lines.append(f"Direct Display: {mode}")
        if monitor is None:
            shown = ("hidden by Direct Display Mode (or no HDMI signal)"
                     if present else "not seen (headset off or disconnected)")
        else:
            shown = str(monitor)
        lines.append(f"Headset (HDMI): {shown}")
    return lines


def current_mode(present, monitor, steamvr):
    if steamvr:
        return "SteamVR is running: the headset is SteamVR's. vive_cam will not start."
    if not WINDOWS:
        return "Linux: no switch needed. vive_cam can start (SteamVR is not running)."
    if not present:
        return "Headset not connected: check the link box (power, USB, HDMI)."
    return "vive_cam can start; it switches SteamVR's Direct Display Mode by itself if needed."


def cmd_status(_args):
    state = headset_state()
    print("\n".join(describe(*state)))
    print()
    print(current_mode(*state))
    return 0


def cmd_vivecam(args):
    steamvr = vive_platform.steamvr_running()
    if not WINDOWS:
        print("Close SteamVR first." if steamvr else current_mode(*headset_state()))
        return 1 if steamvr else 0
    import steamvr_direct
    if steamvr:
        if not args.close_steamvr:
            print(f"SteamVR is running ({', '.join(steamvr)}). Close it (or run: "
                  "python vivecam_mode.py vivecam --close-steamvr).")
            return 1
        print("Closing SteamVR...", flush=True)
        if not steamvr_direct.close_steamvr():
            print("SteamVR is still running. Close it from its window, then try again.")
            return 1

    import vive_display
    import vive_display_win
    if steamvr_direct.is_enabled() is not False:
        steamvr_direct.set_direct_mode(False)
    # Chosen here, so it stays off: vive_cam will not turn it on at its end.
    steamvr_direct.MARKER.unlink(missing_ok=True)
    vive_display.power_on()  # the headset's HDMI only shows up once it is on
    print("Headset on. Waiting for Windows to see its monitor...", flush=True)
    deadline = time.monotonic() + 8
    while (monitor := vive_display_win.find_vive()) is None and time.monotonic() < deadline:
        time.sleep(0.5)
    if monitor is None:
        vive_display.power_off_quietly()
        print("Windows does not see the headset as a monitor: check its HDMI cable "
              "and the link box.")
        return 1
    if not monitor.active:
        print("Headset monitor found, not on the desktop: extending the desktop to it.")
        vive_display_win.extend_desktop()
        time.sleep(2)
        monitor = vive_display_win.find_vive() or monitor
    vive_display.power_off_quietly()  # vive_cam turns it on again when it starts
    print(f"Ready: {monitor}")
    print("vivecam mode (stays until: python vivecam_mode.py steamvr). "
          "Start: python vive_cam.py")
    return 0


def cmd_steamvr(args):
    if not WINDOWS:
        print("Linux: nothing to switch. Stop vive_cam, then start SteamVR.")
        if args.start:
            subprocess.Popen(["xdg-open", STEAMVR_APP])
        return 0
    import steamvr_direct
    if steamvr_direct.is_enabled() is not True:
        steamvr_direct.set_direct_mode(True, keep_running=args.start)
    else:
        print("Direct Display Mode is already on.")
        if args.start and not vive_platform.steamvr_running():
            os.startfile(STEAMVR_APP)
            print("Starting SteamVR.")
    steamvr_direct.MARKER.unlink(missing_ok=True)
    print("SteamVR mode.")
    return 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("status", help="show which mode the headset is in").set_defaults(
        run=cmd_status)
    vivecam = commands.add_parser("vivecam", help="leave the headset in vivecam mode")
    vivecam.add_argument("--close-steamvr", action="store_true",
                         help="close SteamVR first if it is running")
    vivecam.set_defaults(run=cmd_vivecam)
    steamvr = commands.add_parser("steamvr", help="give the headset back to SteamVR")
    steamvr.add_argument("--start", action="store_true", help="and leave SteamVR running")
    steamvr.set_defaults(run=cmd_steamvr)
    args = parser.parse_args()
    if WINDOWS:
        vive_platform.enable_terminal_colors()
    try:
        return args.run(args)
    except (ViveError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
