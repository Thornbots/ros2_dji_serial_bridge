# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class CvTargetBoundaryTest(unittest.TestCase):
    def test_production_methods(self):
        source = (ROOT / 'src/dji_serial_bridge_node.cpp').read_text()
        start = source.index('  struct PendingTx\n')
        end = source.index('\n  };', start) + len('\n  };')
        methods = [source[start:end]]
        for signature in [
            '  bool send_frame(', '  bool emit_frame(', '  void cv_target_callback(',
            '  void target_state_callback(',
        ]:
            start = source.index(signature)
            end = source.index('\n  }', start) + len('\n  }')
            methods.append(source[start:end])
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            (directory / 'bridge_write_methods.inc').write_text('\n'.join(methods))
            binary = directory / 'boundary-test'
            subprocess.run([
                os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra',
                '-Werror', '-pthread', '-I' + str(ROOT / 'include'), '-I' + tmp,
                str(ROOT / 'test/cv_target_boundary.cpp'), str(ROOT / 'src/crc_dji.cpp'),
                '-o', str(binary),
            ], check=True, timeout=60)
            subprocess.run([str(binary)], check=True, timeout=10)


if __name__ == '__main__':
    unittest.main()
