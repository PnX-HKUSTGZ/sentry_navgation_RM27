"""地图包刷新脚本契约：过期判定、参数沿用、备份替换与坐标变换一致性。"""
import importlib.util
from pathlib import Path

import numpy as np
from PIL import Image
import pytest
import yaml

_here = Path(__file__).resolve().parent


def _load(name, file):
    spec = importlib.util.spec_from_file_location(name, _here / file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


prepare = _load('prepare', 'prepare_relocalization_map.py')
refresh = _load('refresh', 'refresh_relocalization_bundle.py')


# 6 m 见方的封闭场地：四周墙体占据，内部空闲，PCD 含地面与墙面。
@pytest.fixture
def field(tmp_path):
    size, res = 60, .1
    image = np.full((size, size), 254, np.uint8)
    image[:3, :] = image[-3:, :] = image[:, :3] = image[:, -3:] = 0
    Image.fromarray(image).save(tmp_path / 'field.pgm')
    (tmp_path / 'field.yaml').write_text(yaml.safe_dump({
        'image': 'field.pgm', 'mode': 'trinary', 'resolution': res, 'origin': [0., 0., 0.],
        'negate': 0, 'occupied_thresh': .65, 'free_thresh': .25}))
    xs = np.arange(0., 6., .05)
    floor = np.array([[x, y, 0.] for x in xs for y in xs])
    walls = np.array([[x, y, z] for z in np.arange(0., 1., .1) for x in xs for y in (0., 5.95)]
                     + [[x, y, z] for z in np.arange(0., 1., .1) for y in xs for x in (0., 5.95)])
    prepare.write_pcd(tmp_path / 'field.pcd', np.vstack([floor, walls]))
    params = tmp_path / 'params.yaml'
    params.write_text(yaml.safe_dump({'rm27_backend': {'ros__parameters': {
        'prior_map.transform': [0.] * 6, 'prior_map.max_correspondence_distance': 1.}}}))
    return tmp_path


def run(field, *extra):
    return refresh.main(['--grid', str(field / 'field.yaml'), '--pcd', str(field / 'field.pcd'),
                         '--params-file', str(field / 'params.yaml'), '--no-build',
                         '--backup-root', str(field / 'backups'), *extra])


# 首次生成、再次运行判定最新；修改 PGM 后 --check 报过期，刷新后旧包进入备份。
def test_refresh_cycle(field):
    bundle = field / 'field.pcd.rm27'
    assert run(field, '--check') == 1
    assert run(field, '--spacing', '1.0') == 0
    first = yaml.safe_load((bundle / 'manifest.yaml').read_text())
    assert first['parameters']['spacing'] == 1.0
    assert run(field, '--check') == 0

    image = np.asarray(Image.open(field / 'field.pgm')).copy()
    image[20:40, 20:23] = 0
    Image.fromarray(image).save(field / 'field.pgm')
    assert run(field, '--check') == 1
    assert run(field) == 0
    second = yaml.safe_load((bundle / 'manifest.yaml').read_text())
    assert second['grid_image_sha256'] == refresh.digest(field / 'field.pgm')
    assert second['parameters']['spacing'] == 1.0  # 沿用旧包参数
    backups = list((field / 'backups').glob('*/previous.rm27/manifest.yaml'))
    assert len(backups) == 1
    assert yaml.safe_load(backups[0].read_text())['version'] == first['version']
    assert run(field, '--check') == 0


# 显式坐标与运行时 prior_map.transform 冲突时拒绝生成，地图包保持不存在。
def test_transform_conflict(field):
    assert run(field, '--map-from-pcd', '0', '0', '1.65', '0', '0', '0') == 2
    assert not (field / 'field.pcd.rm27').exists()


# 仿真 world profile 覆盖基础参数，与 launch 合并规则一致。
def test_world_profile_override(tmp_path):
    params = tmp_path / 'p.yaml'
    params.write_text(yaml.safe_dump({
        'rm27_backend': {'ros__parameters': {'prior_map.transform': [0., 0., 1.65, 0., 0., 0.]}},
        'simulation_world_profiles': {'ros__parameters': {
            'A': {'rm27_backend': {'prior_map.transform': [0.] * 6}}}}}))
    assert refresh.runtime_settings([params], 'A')[0][1] == [0.] * 6
    assert refresh.runtime_settings([params], 'B')[0][1] == [0., 0., 1.65, 0., 0., 0.]


# 运行时参数与地图包坐标不一致也算过期，避免后端报 map_from_pcd differ。
def test_transform_change_marks_stale(field):
    assert run(field, '--spacing', '1.0') == 0
    params = yaml.safe_load((field / 'params.yaml').read_text())
    params['rm27_backend']['ros__parameters']['prior_map.transform'] = [.1, 0., 0., 0., 0., 0.]
    (field / 'params.yaml').write_text(yaml.safe_dump(params))
    assert run(field, '--check') == 1


# 通用模式：不带参数时扫描两侧全部“栅格+同名 PCD”，跳过只有栅格的地图，逐个重建并汇总退出码。
def test_discovers_all_pairs(field, tmp_path, monkeypatch, capsys):
    root = tmp_path / 'bringup'
    for deploy, name in (('simulation', 'A'), ('reality', 'C')):
        (root / 'map' / deploy).mkdir(parents=True, exist_ok=True)
        (root / 'pcd' / deploy).mkdir(parents=True, exist_ok=True)
        (root / 'config' / deploy).mkdir(parents=True, exist_ok=True)
        (root / 'map' / deploy / 'field.pgm').write_bytes((field / 'field.pgm').read_bytes())
        (root / 'map' / deploy / f'{name}.yaml').write_text((field / 'field.yaml').read_text())
        (root / 'pcd' / deploy / f'{name}.pcd').write_bytes((field / 'field.pcd').read_bytes())
        (root / 'config' / deploy / 'minco_params.yaml').write_text((field / 'params.yaml').read_text())
    (root / 'map' / 'simulation' / 'B.yaml').write_text((field / 'field.yaml').read_text())  # 无 PCD
    monkeypatch.setattr(refresh, 'BRINGUP', root)
    common = ['--no-build', '--backup-root', str(tmp_path / 'backups')]

    assert refresh.main(['--check', *common]) == 1
    out = capsys.readouterr().out
    assert '[skip] simulation/B' in out and 'simulation/A' in out and 'reality/C' in out
    assert refresh.main(['--spacing', '1.0', *common]) == 0
    assert (root / 'pcd' / 'simulation' / 'A.pcd.rm27' / 'manifest.yaml').is_file()
    assert (root / 'pcd' / 'reality' / 'C.pcd.rm27' / 'manifest.yaml').is_file()
    assert refresh.main(['--check', *common]) == 0
    assert refresh.main(['--check', '--deploy', 'reality', *common]) == 0
    assert refresh.main(['--check', '--map-name', 'B', *common]) == 2  # 指定了却缺 PCD
    assert refresh.main(['--check', '--bundle', str(tmp_path / 'x'), *common]) == 2  # 多张图不能共用 --bundle


# 回环导航就绪：出生位姿启用且落在空闲格才算就绪；墙上、未启用都要明确报出。
def test_loop_readiness(field, tmp_path):
    def params(enabled, pose):
        path = tmp_path / f'p_{enabled}_{pose[0]}.yaml'
        path.write_text(yaml.safe_dump({'rm27_backend': {'ros__parameters': {
            'prior_map.transform': [0.] * 6, 'startup_pose.enabled': enabled,
            'startup_pose.map_from_base': [*pose, 0., 0., 0., 0.]}}}))
        return path
    grid = field / 'field.yaml'
    [(_, ok, _)] = refresh.loop_readiness([params(True, (3., 3.))], 'field', grid)
    assert ok
    [(_, ok, message)] = refresh.loop_readiness([params(True, (0.05, 3.))], 'field', grid)
    assert not ok and 'not in a free grid cell' in message
    [(_, ok, message)] = refresh.loop_readiness([params(True, (30., 3.))], 'field', grid)
    assert not ok and 'outside' in message
    [(_, ok, message)] = refresh.loop_readiness([params(False, (3., 3.))], 'field', grid)
    assert not ok and 'startup_pose.enabled is false' in message
