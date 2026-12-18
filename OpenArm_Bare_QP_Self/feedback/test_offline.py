"""Unit tests with synthetic messages only. No ROS installation required."""
import csv
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
import observe as o

class Tests(unittest.TestCase):
    def setUp(self):
        self.names = list(o.AXES)
        self.m = Obj(name=["extra"]+self.names[::-1],
                     position=[100,7,6,5,4,3,2,1],velocity=[],effort=[0]*8,
                     header=Obj(stamp=Obj(sec=5,nanosec=1)))

    def test_shuffled(self):
        row = o.sample(self.m,self.names,42)
        self.assertEqual(row[:2],[5000000001,42])
        self.assertEqual(row[2:9],list(range(1,8)))
        self.assertEqual(row[9:16],[""]*7)
        self.assertEqual(len(row),len(o.HEADER))

    def test_missing_effort(self):
        self.m.effort=[]
        a=o.sample(self.m,self.names,1)
        self.assertEqual(a[16:],[""]*7)
        self.assertEqual(o.summarize([a])["missing_effort_rows"],1)

    def test_invalid(self):
        for field,val in [("name",self.names+["J1"]),("position",[]),("effort",[2]),
                          ("velocity",[float("inf")]*8),("position",[float("nan")]*8),
                          ("name",["extra","missing"]+self.names[1:])]:
            old=getattr(self.m,field)
            setattr(self.m,field,val)
            with self.assertRaises(ValueError):
                o.sample(self.m,self.names,12)
            setattr(self.m,field,old)

    def test_default_mapping_and_valid_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"names.csv"
            p.write_text("axis,actual_joint_name\n"+"".join(k+",\n" for k in self.names))
            with self.assertRaises(ValueError):
                o.load_names(p)
            p.write_text("axis,actual_joint_name\n"+"".join(k+","+k+"\n" for k in self.names))
            self.assertEqual(o.load_names(p),self.names)

    def test_stats(self):
        stats=o.summarize([o.sample(self.m,self.names,k) for k in [0,2_000_000,9_000_000]])
        self.assertEqual(stats["non_increasing_header_stamps"],2)
        self.assertEqual(stats["constant_effort_axes"],self.names)
        self.assertEqual(stats["max_receive_gap_ms"],7.)
        self.assertEqual(o.summarize([])["valid_messages"],0)

if __name__=="__main__":
    unittest.main()
