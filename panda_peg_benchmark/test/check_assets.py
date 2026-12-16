"""Offline asset validation. Requires only Python and PyYAML."""
from pathlib import Path
import ast, math, struct, xml.etree.ElementTree as ET
import yaml
ROOT = Path(__file__).resolve().parents[1]

def check():
    cases = yaml.safe_load((ROOT/'config/cases.yaml').read_text())
    assert len(cases)==19
    for p in ROOT.rglob('*.py'):
        ast.parse(p.read_text(), filename=str(p))
    for key,c in cases.items():
        sdf=ET.parse(ROOT/'worlds/gazebo'/f'{key}.sdf').getroot()
        mj=ET.parse(ROOT/'worlds/mujoco'/f'{key}.xml').getroot()
        assert sdf.find('world/model[@name="benchmark_peg"]/static') is None
        assert sdf.find('world/model[@name="hole_fixture"]/static').text=='true'
        assert mj.find('worldbody/body[@name="benchmark_peg"]/freejoint') is not None
        assert (mj.find('equality/weld[@name="peg_attachment"]') is not None)==(c['attachment']=='fixed')
        sg=sdf.findall('world/model[@name="hole_fixture"]/link/collision')
        mg=mj.findall('worldbody/body[@name="hole_fixture"]/geom')
        assert len(sg)==len(mg),key
        for a,b in zip(sg,mg):
            assert a.get('name')==b.get('name')+'_collision'
            if b.get('type')=='box':
                assert all(abs(float(x)-2*float(y))<1e-10 for x,y in zip(a.find('geometry/box/size').text.split(),b.get('size').split()))
        for uri in sdf.findall('.//mesh/uri'):
            assert uri.text.startswith('model://benchmark_meshes/')
            p=ROOT/'worlds/meshes'/uri.text.split('benchmark_meshes/')[1]
            assert p.is_file(),p
        for mesh in mj.findall('asset/mesh'):
            p=ROOT/'worlds/meshes'/mesh.get('file').split('benchmark_meshes/')[1]
            assert p.is_file(),p
        for prop in ['axis','approach_quat_xyzw','fixture_quat_wxyz','peg_center_quat_wxyz']:
            assert abs(sum(x*x for x in c[prop])-1)<1e-8,(key,prop)
        assert math.isclose(math.dist(c['preapproach_xyz'],c['approach_xyz']),.06,abs_tol=1e-9)
        print(f'{key}: SDF/MJCF pair and references OK')
    for p in (ROOT/'worlds/meshes').rglob('*.stl'):
        raw=p.read_bytes(); n=struct.unpack_from('<I',raw,80)[0]
        assert n==12 and len(raw)==84+50*n,p
    print('19 case pairs (38 native world files), mesh integrity, pose metadata and Python syntax passed.')
if __name__=='__main__': check()
