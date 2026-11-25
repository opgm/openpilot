#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import os
import signal
import struct
import subprocess
import time
from pathlib import Path

from opendbc import INCLUDE_PATH
from panda import Panda, PandaDFU
from panda.python.constants import compute_version_hash
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog


def panda_ready() -> bool:
  """Is the panda up and running the firmware we ship?"""
  try:
    # a healthy panda answers on SPI within ~200ms of reset
    if not Panda.wait_for_panda(None, timeout=1):
      cloudlog.warning("no panda found")
      return False
    with Panda(cli=False) as p:
      if p.bootstub:
        cloudlog.warning(f"panda stuck in bootstub, version {p.get_version()}")
        return False
      if not p.up_to_date():
        cloudlog.warning(f"panda firmware out of date, version {p.get_version()}")
        return False
      return True
  except Exception:
    # e.g. SPI protocol mismatch with old firmware
    cloudlog.exception("pandad.panda_check_failed")
    return False


def flash_panda() -> None:
  """Reflash bootstub + app from the ST bootloader. Works from any state the panda can be in."""
  cloudlog.warning("flashing panda")
  HARDWARE.recover_internal_panda()
  assert Panda.wait_for_dfu(None, timeout=5), "panda didn't enter DFU"
  with PandaDFU(None) as dfu:
    dfu.recover()

  assert Panda.wait_for_panda(None, timeout=5), "panda didn't boot into bootstub"
  with Panda(cli=False) as p:
    p.flash()
  cloudlog.warning("done flashing panda")


def tici_panda_serial(firmware: Path) -> str | None:
  # USB may take several seconds to enumerate. Pin the internal device rather
  # than claiming an arbitrary Panda that happens to be attached.
  usb = Path("/sys/bus/usb/devices/1-1.2")
  try:
    serial = (usb / "serial").read_text().strip()
  except OSError:
    return None
  context, handle, _, bootstub = Panda.usb_connect(serial, claim=False, no_error=True)
  if handle is None:
    return None

  try:
    # Panda() configures the bus and heartbeat on connect. Check compatibility
    # with read-only requests before letting the native daemon take ownership.
    versions = handle.controlRead(Panda.REQUEST_IN, 0xdd, 0, 0, 8)
    source = firmware.parents[2]
    expected = struct.pack("<II", compute_version_hash(source / "board/health.h"),
                           compute_version_hash(Path(INCLUDE_PATH) / "opendbc/safety/can.h"))
    if bootstub or versions != expected:
      raise RuntimeError("Tici Panda firmware has a different wire protocol")
    signature = handle.controlRead(Panda.REQUEST_IN, 0xd3, 0, 0, 64) + handle.controlRead(Panda.REQUEST_IN, 0xd4, 0, 0, 64)
    if signature != Panda.get_signature_from_firmware(firmware):
      raise RuntimeError("Tici Panda firmware does not match this build")
  finally:
    handle.close()
    context.close()
  return serial


def main() -> None:
  # signal pandad to close the relay and exit
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  tici = HARDWARE.get_device_type() == "tici"
  tici_firmware = Path(BASEDIR) / "panda_tici/board/obj/panda.bin.signed"
  if tici:
    if not tici_firmware.is_file():
      cloudlog.error("Tici needs a matching STM32F4 Panda firmware build")
      return
  else:
    # check health for lost heartbeat
    try:
      for s in Panda.list():
        with Panda(s) as p:
          health = p.health()
          if p.is_internal() and health["heartbeat_lost"]:
            Params().put_bool("PandaHeartbeatLost", True, block=True)
            cloudlog.event("heartbeat lost", deviceState=health)
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")

  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      count += 1

      args = ["./pandad"]
      if tici:
        serial = tici_panda_serial(tici_firmware)
        if serial is None:
          time.sleep(1)
          continue
        args.append(serial)
      else:
        HARDWARE.reset_internal_panda()
        if not panda_ready():
          flash_panda()
          assert panda_ready(), "panda not ready after flashing"

      # run real pandad
      os.environ['MANAGER_DAEMON'] = 'pandad'
      process = subprocess.Popen(args, cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
      process.wait()
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")
      if tici:
        time.sleep(1)


if __name__ == "__main__":
  main()
