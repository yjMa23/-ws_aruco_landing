"""Lossless integer columns for canonical JSON dyadic proof intervals."""
from fractions import Fraction
import json
import lzma
import struct

CODEC = 'XZ3_DYADIC_INTEGER_COLUMNS_CANONICAL_JSON_V1'
MAX_BYTES = 2**20
MAX_COMPRESSED_BYTES = 2*MAX_BYTES
_MAX_XZ_MEMORY = 8*2**20
_MAX_EXPONENT = 112
_MARK = '$proof_interval'
_HEADER = struct.Struct('>IIBB')


def _wire(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


_PLACEHOLDER_SIZE = len(_wire({_MARK: 0}))
_INTERVAL_PUNCTUATION_SIZE = len(b'["","","",""]')


def _read_canonical(raw):
    value = json.loads(raw)
    if _wire(value) != raw:
        raise ValueError('PROOF_INTEGER_NONCANONICAL_JSON')
    return value


def _looks_like_interval(value):
    return (len(value) == 4 and
            all(type(part) is str and part.startswith(('0x', '-0x')) for part in value))


def _exponent(numerator, denominator):
    if denominator <= 0 or denominator & (denominator-1):
        raise ValueError('PROOF_INTEGER_NOT_DYADIC')
    power = denominator.bit_length()-1
    if power > _MAX_EXPONENT or (power and not (numerator & 1)):
        raise ValueError('PROOF_INTEGER_NONCANONICAL_DYADIC')
    return power


def _to_integers(parts):
    lower, lower_denominator, upper, upper_denominator = [int(part, 16) for part in parts]
    if parts != list(map(hex, (lower, lower_denominator, upper, upper_denominator))):
        raise ValueError('PROOF_INTEGER_NONCANONICAL_HEX')
    lower_exponent = _exponent(lower, lower_denominator)
    upper_exponent = _exponent(upper, upper_denominator)
    common = max(lower_exponent, upper_exponent)
    lower <<= common-lower_exponent
    upper <<= common-upper_exponent
    if lower > upper:
        raise ValueError('PROOF_INTEGER_INVERTED_INTERVAL')
    zigzag = 2*lower if lower >= 0 else -2*lower-1
    return common, zigzag, upper-lower


def _to_interval(exponent, zigzag, gap):
    lower = zigzag//2 if zigzag % 2 == 0 else -(zigzag//2)-1
    upper = lower+gap
    if exponent and not ((lower | upper) & 1):
        raise ValueError('PROOF_INTEGER_NONCANONICAL_EXPONENT')
    a, b = Fraction(lower, 1 << exponent), Fraction(upper, 1 << exponent)
    return list(map(hex, (a.numerator, a.denominator, b.numerator, b.denominator)))


def _column_width(values):
    width = max(1, (max(values, default=0).bit_length()+7)//8)
    if width > 255:
        raise ValueError('PROOF_INTEGER_COLUMN_WIDTH')
    return width


def _pack_columns(values, width):
    words = [value.to_bytes(width, 'little') for value in values]
    return b''.join(map(bytes, zip(*words)))


def _unpack_columns(columns, count, width):
    if width > 1 and not any(columns[(width-1)*count:]):
        raise ValueError('PROOF_INTEGER_COLUMN_WIDTH')
    streams = [columns[index*count:(index+1)*count] for index in range(width)]
    return (int.from_bytes(bytes(word), 'little') for word in zip(*streams))


def compress(raw: bytes) -> bytes:
    """Encode a canonical original within both the original and transformed limits."""
    if not isinstance(raw, bytes) or not 0 < len(raw) <= MAX_BYTES:
        raise ValueError('PROOF_INTEGER_ORIGINAL_SIZE')
    entries = []

    def layout(node):
        if isinstance(node, list):
            if _looks_like_interval(node):
                entries.append(_to_integers(node))
                return {_MARK: 0}
            return [layout(child) for child in node]
        if isinstance(node, dict):
            if _MARK in node:
                raise ValueError('PROOF_INTEGER_RESERVED_MARKER')
            return {key: layout(child) for key, child in node.items()}
        return node

    try:
        structure = _wire(layout(_read_canonical(raw)))
        exponents, lowers, gaps = zip(*entries) if entries else ((), (), ())
        a, b = _column_width(lowers), _column_width(gaps)
        count = len(entries)
        if _HEADER.size+len(structure)+count*(1+a+b) > MAX_BYTES:
            raise ValueError('PROOF_INTEGER_TRANSFORMED_SIZE')
        plain = (_HEADER.pack(len(structure), count, a, b)+structure+bytes(exponents)
                 +_pack_columns(lowers, a)+_pack_columns(gaps, b))
        return lzma.compress(plain, format=lzma.FORMAT_XZ, preset=3)
    except (lzma.LZMAError, RecursionError) as error:
        raise ValueError('PROOF_INTEGER_ENCODING') from error


def decompress(payload: bytes) -> bytes:
    """Read one bounded XZ stream and restore the exact canonical original bytes."""
    # The coarse input bound leaves room for XZ overhead on an incompressible 1 MiB record.
    if not isinstance(payload, bytes) or not 0 < len(payload) <= MAX_COMPRESSED_BYTES:
        raise ValueError('PROOF_INTEGER_COMPRESSED_SIZE')
    try:
        xz = lzma.LZMADecompressor(format=lzma.FORMAT_XZ, memlimit=_MAX_XZ_MEMORY)
        plain = xz.decompress(payload, max_length=MAX_BYTES+1)
        if len(plain) > MAX_BYTES:
            raise ValueError('PROOF_INTEGER_TRANSFORMED_SIZE')
        if not xz.eof or xz.unused_data or xz.check != lzma.CHECK_CRC64:
            raise ValueError('PROOF_INTEGER_XZ_STREAM')
        if len(plain) < _HEADER.size:
            raise ValueError('PROOF_INTEGER_LAYOUT_SIZE')
        size, count, a, b = _HEADER.unpack_from(plain)
        table = _HEADER.size+size
        if not size or not a or not b or table+count*(1+a+b) != len(plain):
            raise ValueError('PROOF_INTEGER_LAYOUT_SIZE')
        fields = table+count
        middle = fields+count*a
        exponents = plain[table:fields]
        if max(exponents, default=0) > _MAX_EXPONENT:
            raise ValueError('PROOF_INTEGER_EXPONENT')
        entries = zip(exponents, _unpack_columns(plain[fields:middle], count, a),
                      _unpack_columns(plain[middle:], count, b))
        remaining = count
        restored_size = size

        def restore(node):
            nonlocal remaining, restored_size
            if isinstance(node, list):
                if _looks_like_interval(node):
                    raise ValueError('PROOF_INTEGER_UNENCODED_INTERVAL')
                return [restore(child) for child in node]
            if isinstance(node, dict):
                if _MARK not in node:
                    return {key: restore(child) for key, child in node.items()}
                if len(node) != 1 or type(node[_MARK]) is not int or node[_MARK] != 0 or not remaining:
                    raise ValueError('PROOF_INTEGER_PLACEHOLDER_COUNT_OR_SHAPE')
                remaining -= 1
                interval = _to_interval(*next(entries))
                # Replacing the marker preserves every surrounding canonical JSON byte.
                restored_size += _INTERVAL_PUNCTUATION_SIZE+sum(map(len, interval))-_PLACEHOLDER_SIZE
                if restored_size > MAX_BYTES:
                    raise ValueError('PROOF_INTEGER_ORIGINAL_SIZE')
                return interval
            return node

        value = restore(_read_canonical(plain[_HEADER.size:table]))
        if remaining:
            raise ValueError('PROOF_INTEGER_PLACEHOLDER_COUNT_OR_SHAPE')
        raw = _wire(value)
        if len(raw) != restored_size or len(raw) > MAX_BYTES:
            raise ValueError('PROOF_INTEGER_ORIGINAL_SIZE')
        return raw
    except (lzma.LZMAError, RecursionError) as error:
        raise ValueError('PROOF_INTEGER_DECODING') from error
