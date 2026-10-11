import sys
from pathlib import Path


package_source = Path(__file__).resolve().parent / 'src' / 'project_control'
if str(package_source) not in sys.path:
    sys.path.insert(0, str(package_source))

from project_control.state_machine_node import main


if __name__ == '__main__':
    main()