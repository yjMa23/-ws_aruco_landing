"""Sensor identity and missing task clocks must not become reachability claims."""
import copy
import math
import unittest
from binding import odometry


class Binding(unittest.TestCase):
    def setUp(self):
        self.row=dict(episode='sensor_coast',tick='193',time_s='1009.65',uav_px='1.93',uav_py='-.965',uav_pz='-5',uav_vx='.2',uav_vy='-.1',uav_vz='0')

    def test_sensor_state_is_reported_but_not_claimed_as_command_driven(self):
        result=odometry([self.row],'sensor_coast',193,1009.65);self.assertEqual(result['position'],[1.93,-.965,-5]);self.assertIsNone(result['command_driven_task_state']);self.assertIsNone(result['necessary_arrival_time_s']);self.assertFalse(result['command_driven_identity_verified'])

    def test_same_time_alone_wrong_episode_tick_duplicate_or_stale_cannot_bind(self):
        for rows,episode,tick,time in (([self.row],'another_episode',193,1009.65),([self.row],'sensor_coast',194,1009.65),([self.row]*2,'sensor_coast',193,1009.65),([self.row],'sensor_coast',193,1009.7)):
            with self.assertRaises(ValueError):odometry(rows,episode,tick,time)

    def test_nonfinite_state_and_clock_cannot_bind(self):
        for key in ('time_s','uav_px','uav_vz'):
            for value in (math.nan,math.inf,-math.inf):
                bad=copy.deepcopy(self.row);bad[key]=str(value)
                with self.assertRaises(ValueError):odometry([bad],'sensor_coast',193,1009.65)
