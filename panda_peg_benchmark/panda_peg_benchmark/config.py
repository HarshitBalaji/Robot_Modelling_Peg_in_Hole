from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import yaml

def share():
    return Path(get_package_share_directory('panda_peg_benchmark'))

def get_case(scenario, case):
    cases = yaml.safe_load((share() / 'config/cases.yaml').read_text())
    key = f'{scenario}_{case}'
    if key not in cases:
        raise ValueError(f'Unknown case {key}. Valid: {", ".join(cases)}')
    return key, cases[key]
