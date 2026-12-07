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

"""Find a Kinco iSMK drive on an RS485 line.

A timeout from the driver node covers several faults at once. The wiring, the baud
rate, the slave id or the selected protocol may all be wrong. This script tries every
combination and prints whatever comes back.

  Modbus RTU     what the driver node speaks
  Kinco RS232    what the drive is set to when it leaves the factory

Both ask for Device_Type, which is read only and never changes. Its lower half always
reads 0x0192, so an answer also proves the word order of 32 bit values.

Every request is a read, so nothing on the drive is changed.
"""

import argparse
import sys
import time

import serial

# Every baud rate the drive supports
BAUDS = [115200, 38400, 19200, 9600]

# Device_Type, addressed the way each protocol expects
DEVICE_TYPE_MODBUS = 0x0400
DEVICE_TYPE_INDEX = 0x1000
DEVICE_TYPE_SUBINDEX = 0x00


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


def kinco_frame(slave_id, index, subindex):
    """Request of the Kinco RS232 protocol that reads one object.

    The frame is always ten bytes long. The index goes out low byte first and the
    last byte is the checksum, which is the two's complement of the rest.
    """
    body = bytes([slave_id, 0x40, index & 0xFF, index >> 8, subindex, 0, 0, 0, 0])
    return body + bytes([(0x100 - (sum(body) & 0xFF)) & 0xFF])


def transfer(port, request, wait):
    """Send one request and return whatever the drive sends back."""
    port.reset_input_buffer()
    port.write(request)
    port.flush()
    time.sleep(wait)
    reply = port.read(port.in_waiting or 1)

    # Adapters that switch direction on their own send our own bytes back to us
    # A write reply repeats the request, so only extra bytes mean a real echo
    echoed = len(reply) > len(request) and reply.startswith(request)
    return reply[len(request) :] if echoed else reply


def parse_ids(text):
    """Turn a text such as 1-16,127 into a list of slave ids."""
    ids = []
    for part in text.split(","):
        if "-" in part:
            low, high = part.split("-")
            ids.extend(range(int(low), int(high) + 1))
        else:
            ids.append(int(part))
    return ids


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port")
    parser.add_argument(
        "--ids",
        default="1-16,127",
        help="slave ids to try, for example 1-247 or 1,2,127",
    )
    parser.add_argument(
        "--wait", type=float, default=0.06, help="seconds to wait for a reply"
    )
    args = parser.parse_args()

    ids = parse_ids(args.ids)
    print(f"port {args.port}, {len(ids)} slave ids, {args.wait} s per request")
    print("read requests only, nothing is written\n")

    got_bytes = False
    bauds_with_bytes = set()
    matches = []

    protocols = (
        ("modbus", lambda i: modbus_frame(i, DEVICE_TYPE_MODBUS, 2)),
        ("kinco232", lambda i: kinco_frame(i, DEVICE_TYPE_INDEX, DEVICE_TYPE_SUBINDEX)),
    )

    for baud in BAUDS:
        try:
            port = serial.Serial(
                args.port, baud, bytesize=8, parity="N", stopbits=1, timeout=args.wait
            )
        except serial.SerialException as error:
            print(f"cannot open the port: {error}")
            return 1

        with port:
            time.sleep(0.05)
            for name, build in protocols:
                replies = 0
                for slave_id in ids:
                    request = build(slave_id)
                    reply = transfer(port, request, args.wait)
                    if not reply:
                        continue

                    got_bytes = True
                    bauds_with_bytes.add(baud)
                    replies += 1
                    print(f"  {baud:>6} {name:<9} id {slave_id:<4} {reply.hex(' ')}")

                    # A reply counts only when it carries the slave id we asked for
                    answered = reply[0] == slave_id and (
                        (
                            name == "modbus"
                            and len(reply) >= 3
                            and reply[1] in (0x03, 0x83)
                        )
                        or (name == "kinco232" and len(reply) == 10)
                    )
                    if answered:
                        matches.append((baud, name, slave_id, reply))

                print(f"  {baud:>6} {name:<9} {replies} replies")

    print()
    if matches:
        print("The drive answered")
        for baud, name, slave_id, reply in matches:
            print(
                f"  baud {baud}, protocol {name}, slave id {slave_id}, reply {reply.hex(' ')}"
            )
        if all(name == "kinco232" for _, name, _, _ in matches):
            print(
                "\nThe drive still speaks the RS232 protocol. Run switch_to_modbus.py to change that."
            )
    elif got_bytes and len(bauds_with_bytes) == len(BAUDS):
        # A drive answers at one baud rate only, so bytes at every rate are not the drive
        print("Bytes came back at every baud rate but none of them parsed")
        print(
            "That is noise or a garbled echo of our own request, not the drive answering"
        )
        print(
            "Check that the port is in RS485 mode, the A and B wiring, the ground reference and the termination"
        )
    elif got_bytes:
        print(
            "Bytes came back but none of them parsed, so the baud rate is probably wrong"
        )
    else:
        print("Nothing answered at any baud rate or slave id")
        print(
            "Check the power, the A and B wiring, the ground reference and the termination"
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
