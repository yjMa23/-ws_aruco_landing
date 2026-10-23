import copy,unittest
import test_capture_center as fixture
from capture_center import centered_channel,forecast
from verify_capture_center import verify_mapping


class IndependentCaptureCenterTest(unittest.TestCase):
    def data(self):
        channels=[];overrides=[]
        for i in range(5):
            channel=fixture.CaptureCenterTest().channel();channel['channel']=i;channels.append(channel)
            if i<3:overrides.append(centered_channel(channel,.55))
        merged=copy.deepcopy(channels)
        for i,change in enumerate(overrides):merged[i].update(change)
        return channels,dict(overrides=overrides,forecast=forecast(merged))
    def test_full_mapping_and_box_cover(self):
        channels,record=self.data();verify_mapping(channels,record,.55)
    def test_changed_intercept_or_inward_ball_rejected(self):
        channels,record=self.data();bad=copy.deepcopy(record);bad['overrides'][0]['nominal']['coefficient'][0]+=.001
        with self.assertRaises(AssertionError):verify_mapping(copy.deepcopy(channels),bad,.55)
        record['forecast'][0]['bounds'][0]*=.99
        with self.assertRaises(AssertionError):verify_mapping(copy.deepcopy(channels),record,.55)
    def test_changed_derivative_rejected(self):
        channels,record=self.data();record['overrides'][1]['mean'][1][2]+=.001
        with self.assertRaises(AssertionError):verify_mapping(channels,record,.55)


if __name__=='__main__':unittest.main()
