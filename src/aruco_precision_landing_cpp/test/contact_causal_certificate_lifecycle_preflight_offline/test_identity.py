"""Changing a valid comparison certificate must still fail frozen transaction identity."""
from copy import deepcopy
import hashlib
from pathlib import Path
import tempfile
import unittest
from audit_lifecycle import bind_actual


class ActualIdentity(unittest.TestCase):
    def test_all24_actual_files_are_bound_including_all_axes_and_raw(self):
        with tempfile.TemporaryDirectory()as directory:
            root=Path(directory);names=['raw.cpj']+[f'owners/axis{a}.cpj'for a in range(6)]+[f'other{i}'for i in range(17)];records=[]
            for name in names:
                p=root/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(name.encode());records.append(dict(path='/retained/actual/'+name,bytes=len(name),sha256=hashlib.sha256(name.encode()).hexdigest()))
            index=dict(actual_files=records);self.assertEqual(len(bind_actual(index,root)),24);(root/'owners/axis2.cpj').write_bytes(b'other valid certificate')
            with self.assertRaises(ValueError):bind_actual(index,root)

    def test_missing_duplicate_or_escaping_inventory_does_not_read_as_frozen(self):
        with tempfile.TemporaryDirectory()as directory:
            root=Path(directory);p=root/'raw.cpj';p.write_bytes(b'x');record=dict(path='/retained/actual/raw.cpj',bytes=1,sha256=hashlib.sha256(b'x').hexdigest())
            for records in ([record]*23,[record]*24,[dict(record,path='/retained/actual/../raw.cpj')]*24):
                with self.assertRaises(ValueError):bind_actual(dict(actual_files=records),root)
