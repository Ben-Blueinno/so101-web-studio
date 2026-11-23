import json
import sys
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lerobot_export import export_lerobot

NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
CONFIG = dict(schema_version=1, robot_model='so101_follower',
              calibration={j: dict(id=i+1, drive_mode=0, homing_offset=0, range_min=100, range_max=4000) for i,j in enumerate(NAMES)},
              motors={j: dict(p=24 if j=='elbow_flex' else 16, i=1 if j=='elbow_flex' else 0, d=32, power_on_cap=250 if j=='elbow_flex' else 1000, active_cap=250 if j=='elbow_flex' else 1000) for j in NAMES})
sys.modules.setdefault('lerobot.robots.so_follower', types.SimpleNamespace(SO101Follower=object))

class Bus:
    def __init__(self):
        self.commands=[]
        self.values={}
        self.torque=0
        self.lock=1
        self.mismatch=False
        self.motors={j:types.SimpleNamespace(model='sts3215') for j in NAMES}
    def read_calibration(self):
        values=json.loads(json.dumps(CONFIG['calibration']))
        if self.mismatch: values['elbow_flex']['homing_offset']=1
        return {j:types.SimpleNamespace(**v) for j,v in values.items()}
    def read(self, reg, joint, **kwargs):
        if reg=='Torque_Enable': return self.torque
        if reg=='Lock': return self.lock
        if reg=='Operating_Mode': return 0
        return self.values.get((reg,joint), 0)
    def write(self, reg, joint, value, **kwargs):
        self.commands.append((reg,joint,value))
        if reg=="Lock": self.lock=value
        self.values[reg,joint]=value

class ExportTest(unittest.TestCase):
    def generated(self,configs=None):
        source=export_lerobot('def route(robot):\n    robot.send_action({"A.elbow_flex.pos": 10})\n',{},configs or {'A':CONFIG})
        scope={}
        exec(compile(source,'generated.py','exec'),scope)
        return scope
    def test_import_has_metadata_without_hardware_side_effects(self):
        scope=self.generated()
        self.assertEqual(scope['ARM_CONFIG']['arms']['A'],CONFIG)
        self.assertTrue(callable(scope['configure_arm']))
    def test_setup_caps_before_integral_and_never_moves_or_unlocks(self):
        scope=self.generated();bus=Bus();robot=types.SimpleNamespace(is_connected=True,bus=bus)
        scope['configure_arm'](robot)
        first_i=next(i for i,c in enumerate(bus.commands) if c==('I_Coefficient','elbow_flex',1))
        cap=bus.commands.index(('Torque_Limit','elbow_flex',250))
        self.assertLess(cap,first_i)
        self.assertTrue(all(c[0] not in ('Torque_Enable','Goal_Position','Lock') for c in bus.commands))
    def test_torque_on_or_calibration_mismatch_refuses_all_writes(self):
        for attr in ('torque','mismatch'):
            scope=self.generated();bus=Bus();setattr(bus,attr,1)
            with self.assertRaises(ValueError):scope['configure_arm'](types.SimpleNamespace(is_connected=True,bus=bus))
            self.assertEqual(bus.commands,[])
    def test_lerobot_unlocked_torque_off_state_is_relocked_before_setup(self):
        scope=self.generated();bus=Bus();bus.lock=0
        scope['configure_arm'](types.SimpleNamespace(is_connected=True,bus=bus))
        self.assertEqual(bus.commands[0], ('Lock','shoulder_pan',1))
        self.assertFalse(any(c[0]=='Lock' and c[2]!=1 for c in bus.commands))
    def test_unknown_tuning_is_not_replaced_by_this_arm(self):
        scope={};exec(export_lerobot('def route(robot):\n    robot.send_action({"A.wrist_roll.pos": 0})\n',{}),scope)
        with self.assertRaises(ValueError): scope['configure_arm'](types.SimpleNamespace(is_connected=True,bus=Bus()))
    def test_verification_round_trip_and_nested_history_rejected(self):
        config=json.loads(json.dumps(CONFIG))
        config['verification']={'name':'Bench A','report':{'schema_version':1,'outcome':'failed','steps':[]}}
        self.assertEqual(self.generated({'A':config})['ARM_CONFIG']['arms']['A']['verification'],config['verification'])
        config['verification']['report']['configuration']={'verification':{}}
        with self.assertRaises(ValueError): self.generated({'A':config})
    def test_invalid_gain_rejected_before_export(self):
        config=json.loads(json.dumps(CONFIG));config['motors']['elbow_flex']['i']=999
        with self.assertRaises(ValueError): self.generated({'A':config})

if __name__=='__main__': unittest.main()
