#Will be reorganized prior to the updates in IO map

import struct
from typing import Tuple

import snap7
from snap7.util import get_bool, set_bool, set_real


class PLCInterface:
    """Wraps one snap7 client connection to an S7 PLC."""

    def __init__(self, ip: str, rack: int = 0, slot: int = 1):
        self.ip = ip
        self.rack = rack
        self.slot = slot
        self._client = snap7.client.Client()

    def connect(self) -> None:
        self._client.connect(self.ip, self.rack, self.slot)

    def disconnect(self) -> None:
        self._client.disconnect()

    @property
    def is_connected(self) -> bool:
        return self._client.get_connected()

    def read_bool(self, db_number: int, byte_index: int, bit_index: int) -> bool:
        data = self._client.db_read(db_number, byte_index, 1)
        return get_bool(data, 0, bit_index)

    def write_bool(self, db_number: int, byte_index: int, bit_index: int, value: bool) -> None:
        
        data = self._client.db_read(db_number, byte_index, 1)
        set_bool(data, 0, bit_index, value)
        self._client.db_write(db_number, byte_index, data)

    def read_real(self, db_number: int, byte_index: int) -> float:
        data = self._client.db_read(db_number, byte_index, 4)
        return struct.unpack(">f", data)[0]

    def write_real(self, db_number: int, byte_index: int, value: float) -> None:
        payload = bytearray(4)
        set_real(payload, 0, value)
        self._client.db_write(db_number, byte_index, payload)

    def read_coordinate(self, db_number: int, start_byte: int) -> Tuple[float, float, float]:
        
        data = self._client.db_read(db_number, start_byte, 12)
        return struct.unpack(">fff", data)

    def write_coordinate(self, db_number: int, start_byte: int, x: float, y: float, z: float) -> None:
        payload = bytearray(12)
        set_real(payload, 0, x)
        set_real(payload, 4, y)
        set_real(payload, 8, z)
        self._client.db_write(db_number, start_byte, payload)
