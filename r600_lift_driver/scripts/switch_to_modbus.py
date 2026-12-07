#!/usr/bin/env python3

# Copyright (c) 2026, ROAS Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Switch a Kinco iSMK drive from the RS232 protocol over to Modbus RTU.

Every drive leaves the factory listening for the Kinco RS232 protocol, so the driver
node gets no answer until this has been run once on that drive.

In object 6510.0C bit 0 picks the protocol and bit 1 says when the change takes
effect. Writing 0x00 picks Modbus at once and cuts this link before the store command
can go out, so the change would be lost. Writing 0x02 waits for the restart instead.

  1. 6510.0C = 0x02   pick Modbus, effective after the restart
  2. 2FF0.01 = 1      store the configuration
  3. power cycle the drive

Sending 01 06 86 C0 00 01 61 7E over Modbus later puts the drive back on RS232 for
KincoServo3. That changes RAM only, so a power cycle returns it to Modbus.
"""

import argparse
import sys
import time

import serial

# Objects addressed as index and sub index by the RS232 protocol
PROTOCOL_SELECT = (0x6510, 0x0C)
STORE_PARAMETERS = (0x2FF0, 0x01)

# The same protocol object, but at the address Modbus uses for it
PROTOCOL_SELECT_MODBUS = 0x86C0

# Function codes of the RS232 protocol
READ = 0x40
WRITE_ONE_BYTE = 0x2F
WRITE_ACCEPTED = 0x60

# Values and bit masks of the protocol object
SELECT_MODBUS_ON_RESTART = 0x02
PROTOCOL_IS_RS232 = 0x01
APPLIED_ON_RESTART = 0x02


def crc16(data):
    """Checksum of a Modbus RTU frame. It is appended low byte first."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def modbus_frame(slave_id, address, count):
    """Modbus request that reads count registers starting at address."""
    body = bytes(
        [slave_id, 0x03, address >> 8, address & 0xFF, count >> 8, count & 0xFF]
    )
    crc = crc16(body)
    return body + bytes([crc & 0xFF, crc >> 8])


def frame(slave_id, function, index, subindex, data=0):
    """Request of the Kinco RS232 protocol.

    The frame is always ten bytes long. The index and the data go out low byte first
    and the last byte is the checksum, which is the two's complement of the rest.
    """
    body = bytes(
        [
            slave_id,
            function,
            index & 0xFF,
            index >> 8,
            subindex,
            data & 0xFF,
            (data >> 8) & 0xFF,
            (data >> 16) & 0xFF,
            (data >> 24) & 0xFF,
        ]
    )
    return body + bytes([(0x100 - (sum(body) & 0xFF)) & 0xFF])


def transfer(port, request, label):
    """Send one request, show both directions and return the reply."""
    port.reset_input_buffer()
    port.write(request)
    port.flush()
    time.sleep(0.1)
    reply = port.read(port.in_waiting or 1)

    # Adapters that switch direction on their own send our own bytes back to us
    # A write reply repeats the request, so only extra bytes mean a real echo
    if len(reply) > len(request) and reply.startswith(request):
        reply = reply[len(request) :]

    print(f"  {label}")
    print(f"    sent  {request.hex(' ')}")
    print(f"    recv  {reply.hex(' ') if reply else '(nothing)'}")
    return reply


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port")
    parser.add_argument("--id", type=int, default=1, help="slave id of the drive")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--apply",
        action="store_true",
        help="write, otherwise only read the current setting",
    )
    args = parser.parse_args()

    try:
        port = serial.Serial(
            args.port, args.baud, bytesize=8, parity="N", stopbits=1, timeout=0.2
        )
    except serial.SerialException as error:
        print(f"cannot open the port: {error}")
        return 1

    with port:
        time.sleep(0.05)

        print("current protocol selection")
        reply = transfer(port, frame(args.id, READ, *PROTOCOL_SELECT), "read 6510.0C")
        if len(reply) != 10:
            # Silence most often means the drive is already on Modbus, which is the
            # state we want, so ask the same object again there before blaming the wiring
            modbus_reply = transfer(
                port,
                modbus_frame(args.id, PROTOCOL_SELECT_MODBUS, 1),
                "read 0x86C0 in Modbus",
            )
            if len(modbus_reply) >= 3 and modbus_reply[1] == 0x03:
                print("\nThe drive already speaks Modbus, so there is nothing to do.")
                return 0

            print("\nThe drive answered neither protocol, so nothing was changed.")
            print("Run probe_drive.py to find the baud rate and the slave id first.")
            return 1

        value = reply[5]
        protocol = "RS232" if value & PROTOCOL_IS_RS232 else "Modbus"
        timing = (
            "applied on restart"
            if value & APPLIED_ON_RESTART
            else "applied immediately"
        )
        print(f"    value 0x{value:02X} is {protocol}, {timing}")

        if not value & PROTOCOL_IS_RS232:
            print("\nModbus is already selected, so there is nothing to do.")
            return 0

        if not args.apply:
            print("\nThis was a dry run. Add --apply to switch the drive over.")
            return 0

        print("\nswitching")
        reply = transfer(
            port,
            frame(args.id, WRITE_ONE_BYTE, *PROTOCOL_SELECT, SELECT_MODBUS_ON_RESTART),
            "write 6510.0C = 0x02",
        )
        if len(reply) != 10 or reply[1] != WRITE_ACCEPTED:
            print("\nThe drive refused the write, so nothing was stored.")
            return 1

        time.sleep(0.1)
        reply = transfer(
            port,
            frame(args.id, WRITE_ONE_BYTE, *STORE_PARAMETERS, 1),
            "write 2FF0.01 = 1",
        )
        if len(reply) != 10 or reply[1] != WRITE_ACCEPTED:
            print(
                "\nThe drive refused the store command, so the change is only in RAM."
            )
            return 1

        time.sleep(0.6)
        print("\nStored. Power cycle the drive and Modbus RTU becomes active.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
