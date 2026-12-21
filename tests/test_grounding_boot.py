"""Launcher ownership checks with fake processes; never boots a robot."""
import importlib.util
from pathlib import Path
import sys,tempfile,io
from unittest import TestCase,main
from unittest.mock import patch,Mock
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('boot_with_grounding',ROOT/'scripts/boot_with_grounding.py')
boot=importlib.util.module_from_spec(spec);spec.loader.exec_module(boot)

class BootTests(TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)
        self.patches=[patch.object(boot,'ROOT',self.root),patch.object(sys,'argv',['boot']),
                      patch.object(boot.signal,'signal'),patch.dict(boot.os.environ,{'PIPER_GROUNDING_CONFIG':str(self.root/'fixture.local.yaml')})]
        for p in self.patches:p.start()
    def tearDown(self):
        for p in reversed(self.patches):p.stop()
        self.tmp.cleanup()
    def test_without_opt_in_only_robot_boot_is_started(self):
        process=Mock();process.poll.return_value=0;process.returncode=0
        with patch.object(boot.subprocess,'Popen',return_value=process) as spawn:
            self.assertEqual(boot.main(),0)
            self.assertEqual(spawn.call_count,1)
            self.assertEqual(spawn.call_args.args[0][:2],['rbnx','boot'])
            process.send_signal.assert_not_called()
    def test_missing_adapter_build_prevents_robot_boot(self):
        (self.root/'fixture.local.yaml').write_text('fixture: example\n')
        with patch.object(boot.subprocess,'Popen') as spawn:
            with self.assertRaisesRegex(RuntimeError,'Build the optional adapter'):boot.main()
            spawn.assert_not_called()
    def test_failed_adapter_prevents_robot_boot(self):
        (self.root/'fixture.local.yaml').write_text('fixture: example\n')
        python=self.root/'tools/pixel_grounding/rbnx-build/venv/bin/python';python.parent.mkdir(parents=True);python.touch()
        process=Mock();process.poll.return_value=1
        with patch.object(boot.subprocess,'Popen',return_value=process) as spawn:
            with self.assertRaisesRegex(RuntimeError,'exited before startup'):boot.main()
            self.assertEqual(spawn.call_count,1)
            self.assertNotEqual(spawn.call_args.args[0][0],'rbnx')
            process.send_signal.assert_not_called()

    def test_adapter_exit_stops_only_the_robot_boot_owned_by_launcher(self):
        (self.root/'fixture.local.yaml').write_text('fixture: example\n')
        python=self.root/'tools/pixel_grounding/rbnx-build/venv/bin/python'
        python.parent.mkdir(parents=True);python.touch()
        adapter=Mock();adapter.poll.side_effect=[None,None,1,1]
        robot=Mock();robot.poll.return_value=None
        health=io.BytesIO(b'{"adapter":"commonSkill-pixel-grounding"}')
        with patch.object(boot.subprocess,'Popen',side_effect=[adapter,robot]) as spawn, \
                patch.object(boot.urllib.request,'urlopen',return_value=health), \
                patch.object(boot.time,'sleep'):
            with self.assertRaisesRegex(RuntimeError,'Grounding adapter stopped'):
                boot.main()
            self.assertEqual(spawn.call_count,2)
            robot.send_signal.assert_called_once_with(boot.signal.SIGTERM)
            adapter.send_signal.assert_not_called()

if __name__=='__main__':main()
