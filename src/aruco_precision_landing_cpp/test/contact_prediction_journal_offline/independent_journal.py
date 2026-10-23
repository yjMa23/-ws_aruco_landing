"""Standard-library reader for the producer's definite-length CBOR subset.

This does not call the native decoder or a CBOR package. The command compares
every record with native-decoded JSON, including float bits and tag-1 bytes.
It validates representation only; source mathematics and task gates are separate.
"""
import argparse
import collections
import json
import lzma
import math
from pathlib import Path
import struct

MAGIC = b"CPJCB001"
MAX_PAYLOAD = 16 * 1024 * 1024
TRAJECTORY = {"setup", "frame", "frame_timing", "summary"}


def reject(message):
    raise ValueError(message)


def pairs(items):
    result = {}
    for key, value in items:
        if key in result:
            reject("duplicate map key")
        result[key] = value
    return result


def load_json(data):
    return json.loads(data, object_pairs_hook=pairs,
                      parse_constant=lambda _: reject("nonfinite JSON"))


class Cbor:
    def __init__(self, data):
        self.data, self.pos = data, 0

    def take(self, count):
        if count < 0 or count > len(self.data) - self.pos:
            reject("truncated CBOR")
        start = self.pos
        self.pos += count
        return self.data[start:self.pos]

    def value(self, depth=0):
        head = self.take(1)[0]
        major, info = head >> 5, head & 31
        if major == 7:
            if info in (20, 21, 22):
                return {20: False, 21: True, 22: None}[info]
            if info not in (25, 26, 27):
                reject("non-JSON CBOR simple value")
            result = struct.unpack({25: ">e", 26: ">f", 27: ">d"}[info],
                                   self.take({25: 2, 26: 4, 27: 8}[info]))[0]
            if not math.isfinite(result):
                reject("nonfinite CBOR")
            return result
        if info < 24:
            size = info
        elif info in (24, 25, 26, 27):
            size = int.from_bytes(self.take(1 << (info - 24)), "big")
        else:
            reject("indefinite or reserved CBOR length")
        if major == 0:
            return size
        if major == 1:
            if size > (1 << 63) - 1:
                reject("negative integer outside producer int64")
            return -1 - size
        if major == 3:
            return self.take(size).decode("utf-8", errors="strict")
        if major not in (4, 5):
            reject("CBOR binary or semantic tag outside producer subset")
        if depth >= 64:
            reject("nesting exceeds64")
        # Each array item needs >=1 byte and each map pair >=2 bytes.
        if size > (len(self.data) - self.pos) // (2 if major == 5 else 1):
            reject("impossible CBOR container size")
        if major == 4:
            return [self.value(depth + 1) for _ in range(size)]
        result = {}
        for _ in range(size):
            key = self.value(depth + 1)
            if not isinstance(key, str) or key in result:
                reject("nonstring or duplicate CBOR map key")
            result[key] = self.value(depth + 1)
        return result


def shape(value, depth=0):
    """Return maximum container depth and reject out-of-contract JSON values."""
    if isinstance(value, float) and not math.isfinite(value):
        reject("nonfinite number")
    if isinstance(value, (list, dict)):
        if depth >= 64:
            reject("nesting exceeds64")
        children = value.values() if isinstance(value, dict) else value
        return max([depth + 1] + [shape(child, depth + 1) for child in children])
    return depth


def payload_value(tag, payload):
    if tag == 0:
        decoder = Cbor(payload)
        result = decoder.value()
        if decoder.pos != len(payload):
            reject("trailing CBOR")
    elif tag == 1:
        try:
            result = load_json(payload)
        except RecursionError as error:
            raise ValueError("JSON nesting exceeds64") from error
    else:
        reject("unknown tag")
    shape(result)
    if not isinstance(result, dict) or not isinstance(result.get("record"), str):
        reject("record object required")
    if (result["record"] in TRAJECTORY) != (tag == 1):
        reject("tag and record differ")
    return result


def records(stream):
    if stream.read(8) != MAGIC:
        reject("invalid magic")
    while True:
        header = stream.read(5)
        if not header:
            return
        if len(header) != 5:
            reject("truncated header")
        tag, size = header[0], int.from_bytes(header[1:], "little")
        if tag not in (0, 1) or not 1 <= size <= MAX_PAYLOAD:
            reject("invalid tag or length")
        payload = stream.read(size)
        if len(payload) != size:
            reject("truncated payload")
        yield tag, payload, payload_value(tag, payload)


def exact(left, right, path="$"):
    if type(left) is not type(right):
        reject("type differs at " + path)
    if isinstance(left, dict):
        if list(left) != list(right):
            reject("map keys/order differ at " + path)
        for key in left:
            exact(left[key], right[key], path + "." + key)
    elif isinstance(left, list):
        if len(left) != len(right):
            reject("array length differs at " + path)
        for index, (a, b) in enumerate(zip(left, right)):
            exact(a, b, path + "[" + str(index) + "]")
    elif isinstance(left, float):
        if struct.pack(">d", left) != struct.pack(">d", right):
            reject("float bits differ at " + path)
    elif left != right:
        reject("value differs at " + path)


def opened(path):
    return lzma.open(path, "rb") if str(path).endswith(".xz") else open(path, "rb")


def compare(wire, decoded):
    counts = collections.Counter()
    max_depth = total = 0
    with opened(wire) as stream, opened(decoded) as lines:
        for index, (tag, payload, value) in enumerate(records(stream)):
            line = lines.readline()
            if not line.endswith(b"\n"):
                reject("missing decoded record " + str(index))
            if tag == 1 and payload != line[:-1]:
                reject("trajectory bytes differ at " + str(index))
            exact(value, load_json(line))
            max_depth = max(max_depth, shape(value))
            counts[value["record"]] += 1
            total += 1
        if lines.read(1):
            reject("extra decoded records")
    if counts["setup"] != 1 or counts["summary"] != 1 or counts["frame"] != counts["frame_timing"]:
        reject("incomplete source journal")
    return dict(records=total, record_counts=dict(counts), maximum_depth=max_depth,
                all_float_bits_and_types_equal=True, trajectory_bytes_equal=True,
                source_mathematics_or_gate_qualification=False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("wire", type=Path)
    parser.add_argument("decoded", type=Path)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    result = compare(args.wire, args.decoded)
    with args.report.open("x") as output:
        json.dump(result, output, indent=2)
        output.write("\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
