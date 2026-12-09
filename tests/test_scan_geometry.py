from pathlib import Path
import subprocess,unittest
class NativeScanGeometryTests(unittest.TestCase):
    def test_compiled_lattice_and_invalid_return_contract(self):
        w=Path(__file__).resolve().parents[1]
        result=subprocess.run([str(w/'build/lidar3d_sim/test_scan_geometry')],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
