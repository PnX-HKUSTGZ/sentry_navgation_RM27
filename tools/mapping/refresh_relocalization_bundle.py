#!/usr/bin/env python3
"""栅格地图或先验 PCD 改动后，一次性重建并安装后端重定位地图包。

不带参数时扫描 launch_bringup 中 simulation/reality 两侧所有同名的 map/<deploy>/<名字>.yaml
与 pcd/<deploy>/<名字>.pcd，只重建过期的地图包，最后统一重建一次 launch_bringup。
可用 --deploy 只处理一侧、--map-name 只处理一张图，或用 --grid/--pcd 处理仓库外的地图。

每张图：解析运行时 prior_map.transform → 判断地图包是否过期 → 沿用旧包生成参数调用
prepare_relocalization_map.py → 校验覆盖率 → 备份旧包并替换。
只替换 <prior_pcd>.rm27（或 --bundle 指定目录），不修改 PGM、PCD 和参数文件。
"""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
BRINGUP = REPO / 'src' / 'pnx-launch' / 'launch_bringup'
GENERATOR = Path(__file__).resolve().with_name('prepare_relocalization_map.py')
# 生成器参数名与旧 manifest.parameters 键的对应；输入/输出路径每次重新解析，不沿用。
REUSED = {
    'spacing': '--spacing', 'height': '--height', 'clearance': '--clearance', 'range': '--range',
    'angular_deg': '--angular-deg', 'elevation': '--elevation', 'voxel': '--voxel',
    'max_points': '--max-points', 'max_views': '--max-views',
    'alignment_pairs': '--alignment-pairs', 'alignment_tolerance': '--alignment-tolerance',
}


class RefreshError(RuntimeError):
    """可预期的输入或一致性错误，以退出码 2 结束。"""


def digest(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def grid_image(grid_yaml):
    meta = yaml.safe_load(Path(grid_yaml).read_text(encoding='utf-8')) or {}
    if 'image' not in meta:
        raise RefreshError(f'{grid_yaml} has no image field')
    return (Path(grid_yaml).parent / meta['image']).resolve()


DEPLOYS = ('simulation', 'reality')


def resource_pair(deploy, name):
    return BRINGUP / 'map' / deploy / f'{name}.yaml', BRINGUP / 'pcd' / deploy / f'{name}.pcd'


def resolve_targets(args):
    """返回待处理的 (deploy, 名字, grid, pcd, bundle) 列表，名字同时是 world profile 键。"""
    if args.grid or args.pcd:
        # 仓库外地图（如实车 prior_pcd_file:=/abs/x.pcd）；--deploy 仍用于选择参数文件。
        if not (args.grid and args.pcd):
            raise RefreshError('--grid and --pcd must be given together')
        grid, pcd = Path(args.grid).resolve(), Path(args.pcd).resolve()
        targets = [(args.deploy, args.map_name or pcd.stem, grid, pcd)]
    else:
        deploys = [args.deploy] if args.deploy else list(DEPLOYS)
        targets = []
        for deploy in deploys:
            names = [args.map_name] if args.map_name else sorted(
                p.stem for p in (BRINGUP / 'map' / deploy).glob('*.yaml'))
            for name in names:
                grid, pcd = resource_pair(deploy, name)
                if not grid.is_file():
                    continue
                if not pcd.is_file():
                    if args.map_name:
                        raise RefreshError(f'{deploy}/{name}: missing prior PCD {pcd}')
                    print(f'[skip] {deploy}/{name}: no pcd/{deploy}/{name}.pcd (grid-only map)')
                    continue
                targets.append((deploy, name, grid, pcd))
        if not targets:
            where = f'{"/".join(deploys)}' + (f' map {args.map_name}' if args.map_name else '')
            raise RefreshError(f'no grid+PCD pair found for {where}')
    if args.bundle and len(targets) != 1:
        raise RefreshError('--bundle needs exactly one map')
    resolved = []
    for deploy, name, grid, pcd in targets:
        for path in (grid, pcd, grid_image(grid) if grid.is_file() else grid):
            if not path.is_file():
                raise RefreshError(f'missing input: {path}')
        bundle = Path(args.bundle).resolve() if args.bundle else Path(str(pcd) + '.rm27')
        resolved.append((deploy, name, grid, pcd, bundle))
    return resolved


def runtime_settings(params_files, key):
    """读取各参数文件最终生效的 prior_map.transform 与对应距离，含仿真 world profile 覆盖。"""
    found = []
    for path in params_files:
        configuration = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
        backend = dict(configuration.get('rm27_backend', {}).get('ros__parameters', {}))
        profile = (configuration.get('simulation_world_profiles', {})
                   .get('ros__parameters', {}).get(key, {}) if key else {})
        backend.update(profile.get('rm27_backend', {}))
        if 'prior_map.transform' not in backend:
            continue
        transform = [float(v) for v in backend['prior_map.transform']]
        if len(transform) != 6 or not np.isfinite(transform).all():
            raise RefreshError(f'{path}: invalid prior_map.transform {transform}')
        if str(backend.get('recovery.map_bundle', '') or ''):
            print(f'[warn] {path}: recovery.map_bundle is set; make sure --bundle points to it')
        found.append((Path(path), transform,
                      float(backend.get('prior_map.max_correspondence_distance', 1.0))))
    return found


def loop_readiness(params_files, key, grid):
    """回环导航（localization_mode:=loop）额外依赖出生位姿；检查各参数文件是否启用且位于栅格空闲区。

    地图包对回环模式只提供 map.pcd 背景，由上面的过期判断一并保证；这里不影响退出码。
    """
    from PIL import Image

    meta = yaml.safe_load(Path(grid).read_text(encoding='utf-8')) or {}
    image = np.asarray(Image.open(grid_image(grid)).convert('L'))
    probability = image / 255. if meta.get('negate', 0) else 1. - image / 255.
    results = []
    for path in params_files:
        configuration = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
        backend = dict(configuration.get('rm27_backend', {}).get('ros__parameters', {}))
        profile = (configuration.get('simulation_world_profiles', {})
                   .get('ros__parameters', {}).get(key, {}) if key else {})
        backend.update(profile.get('rm27_backend', {}))
        if backend.get('startup_pose.enabled') is not True:
            results.append((Path(path).name, False, 'startup_pose.enabled is false; set the measured spawn pose to use loop mode'))
            continue
        x, y = [float(v) for v in backend.get('startup_pose.map_from_base', [0.] * 6)[:2]]
        ox, oy, yaw = (list(meta.get('origin', [0., 0., 0.])) + [0.])[:3]
        dx, dy = x - ox, y - oy
        u = (np.cos(yaw) * dx + np.sin(yaw) * dy) / meta['resolution']
        v = (-np.sin(yaw) * dx + np.cos(yaw) * dy) / meta['resolution']
        col, row = int(np.floor(u)), image.shape[0] - 1 - int(np.floor(v))
        if not (0 <= row < image.shape[0] and 0 <= col < image.shape[1]):
            results.append((Path(path).name, False, f'startup pose ({x:.2f}, {y:.2f}) is outside the grid'))
        elif probability[row, col] >= meta['free_thresh']:
            results.append((Path(path).name, False, f'startup pose ({x:.2f}, {y:.2f}) is not in a free grid cell'))
        else:
            results.append((Path(path).name, True, f'startup pose ({x:.2f}, {y:.2f}) in free space'))
    return results


def default_params_files(deploy):
    if not deploy:
        return []
    directory = BRINGUP / 'config' / deploy
    return [p for p in (directory / 'nav2_params.yaml', directory / 'minco_params.yaml') if p.is_file()]


def load_manifest(bundle):
    path = bundle / 'manifest.yaml'
    if not path.is_file():
        return None
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def stale_reasons(bundle, manifest, grid, pcd, transform):
    """返回地图包与当前输入不一致的全部原因；空列表表示可直接使用。"""
    if manifest is None:
        return [f'no bundle at {bundle}']
    reasons = []
    expected = {
        'source_pcd_sha256': digest(pcd), 'grid_yaml_sha256': digest(grid),
        'grid_image_sha256': digest(grid_image(grid)),
    }
    for field, value in expected.items():
        if manifest.get(field) != value:
            reasons.append(f'{field} differs (bundle {str(manifest.get(field))[:8]}, current {value[:8]})')
    if manifest.get('format') != 'rm27_reference_map_v1' or manifest.get('frame') != 'map':
        reasons.append('unsupported bundle format/frame')
    if transform is not None and not np.allclose(manifest.get('map_from_pcd', []), transform, atol=1e-9):
        reasons.append(f'map_from_pcd {manifest.get("map_from_pcd")} != runtime prior_map.transform {transform}')
    members = [(manifest.get('map'), manifest.get('map_sha256'))]
    members += [(v.get('cloud'), v.get('sha256')) for v in manifest.get('views', [])]
    for name, value in members:
        path = bundle / str(name)
        if not path.is_file() or digest(path) != value:
            reasons.append(f'bundle member missing or modified: {name}')
            break
    return reasons


def generator_arguments(previous, overrides):
    """沿用旧包生成参数；没有旧包时使用生成器默认值。命令行覆盖优先。"""
    parameters = dict((previous or {}).get('parameters') or {})
    parameters.update({k: v for k, v in overrides.items() if v is not None})
    arguments = []
    for key, flag in REUSED.items():
        value = parameters.get(key)
        if value is None:
            continue
        if key == 'alignment_pairs':
            pairs = Path(value) if Path(value).is_absolute() else REPO / value
            if not pairs.is_file():
                raise RefreshError(f'previous bundle used alignment pairs {value}, but the file is missing; '
                                   'restore it or pass --alignment-pairs')
            value = str(pairs)
        values = value if isinstance(value, (list, tuple)) else [value]
        arguments += [flag, *map(str, values)]
    return arguments, parameters


def rebuild_install(bundles, ros_setup):
    """重建一次 launch_bringup，使 symlink install 跟上新增/删除的视点文件，并逐个核对。"""
    inside = []
    for bundle in bundles:
        try:
            inside.append((bundle, bundle.relative_to(BRINGUP)))
        except ValueError:
            print(f'[info] {bundle} is outside launch_bringup; nothing to install')
    share = REPO / 'install' / 'launch_bringup' / 'share' / 'launch_bringup'
    if not inside:
        return []
    if not share.is_dir():
        print('[info] install/launch_bringup not found; build the workspace before launching')
        return []
    launch = share / 'launch'
    symlink = any(p.is_symlink() for p in launch.iterdir()) if launch.is_dir() else True
    command = (f'source {ros_setup} && colcon build --base-paths src --packages-select launch_bringup'
               + (' --symlink-install' if symlink else ''))
    print(f'\n[build] {command}')
    subprocess.run(['bash', '-c', command], cwd=REPO, check=True)
    verified = []
    for bundle, relative in inside:
        installed = share / relative
        manifest_path = installed / 'manifest.yaml'
        if not manifest_path.is_file() or digest(manifest_path) != digest(bundle / 'manifest.yaml'):
            raise RefreshError(f'installed manifest does not match {bundle}; rebuild launch_bringup manually')
        manifest = load_manifest(installed)
        missing = [v['cloud'] for v in manifest['views'] if not (installed / v['cloud']).is_file()]
        if missing:
            raise RefreshError(f'installed bundle misses {len(missing)} view clouds, e.g. {missing[0]}')
        verified.append(installed)
    return verified


def refresh_one(target, args):
    """处理一张图；返回 'ok' / 'stale' / 'updated'，错误抛 RefreshError。"""
    deploy, key, grid, pcd, bundle = target
    params_files = args.params_file or default_params_files(deploy)
    runtime = runtime_settings(params_files, key)
    transforms = {tuple(t) for _, t, _ in runtime}
    if len(transforms) > 1:
        detail = '; '.join(f'{p.name}={t}' for p, t, _ in runtime)
        raise RefreshError(f'params files disagree on prior_map.transform: {detail}')
    previous = load_manifest(bundle)
    transform = list(next(iter(transforms))) if transforms else None
    if args.map_from_pcd is not None:
        if transform is not None and not np.allclose(args.map_from_pcd, transform, atol=1e-9):
            raise RefreshError(f'--map-from-pcd {args.map_from_pcd} conflicts with runtime '
                               f'prior_map.transform {transform}; the backend would reject the bundle')
        transform = list(args.map_from_pcd)
    if transform is None:
        if previous is None:
            raise RefreshError('cannot determine map_from_pcd: pass --deploy, --params-file or --map-from-pcd')
        transform = [float(v) for v in previous['map_from_pcd']]
        print(f'[warn] no params file checked; reusing previous map_from_pcd {transform}')
    max_corr = min((c for _, _, c in runtime), default=1.0)

    print(f'grid  : {grid}\nimage : {grid_image(grid)}\npcd   : {pcd}\nbundle: {bundle}')
    print(f'map_from_pcd: {transform}' + (f' (checked against {len(runtime)} params file(s))' if runtime else ''))
    for name, ok, message in loop_readiness(params_files, key, grid):
        print(f'[loop] {name}: {"ready" if ok else "not ready"} - {message}')
    reasons = stale_reasons(bundle, previous, grid, pcd, transform)
    if not reasons and not args.force:
        print('[ok] bundle is up to date')
        return 'ok'
    for reason in reasons:
        print(f'[stale] {reason}')
    if args.check:
        return 'stale' if reasons else 'ok'

    stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
    base = Path(args.backup_root).resolve() / f'{deploy or "custom"}_{key}_{stamp}'
    base.parent.mkdir(parents=True, exist_ok=True)
    for index in range(100):  # 同一秒内多次刷新时追加序号，绝不复用已有备份目录。
        work = base.with_name(base.name + (f'-{index}' if index else ''))
        try:
            work.mkdir()
            break
        except FileExistsError:
            continue
    else:
        raise RefreshError(f'cannot allocate a backup directory next to {base}')
    extra, used = generator_arguments(previous, {'spacing': args.spacing, 'alignment_pairs': args.alignment_pairs})
    staged = work / 'new.rm27'
    command = [sys.executable, '-I', str(GENERATOR), '--pcd', str(pcd), '--grid', str(grid),
               '--output', str(staged), '--map-from-pcd', *map(str, transform), *extra]
    print('[generate] ' + ' '.join(command))
    try:
        result = subprocess.run(command, cwd=REPO, check=True, capture_output=True, text=True)
    except subprocess.CalledProcessError as error:
        lines = (error.stderr or '').strip().splitlines()
        raise RefreshError('generator failed: ' + (lines[-1] if lines else f'exit code {error.returncode}'))
    report = json.loads(result.stdout)
    coverage = report['coverage']['p95_m']
    if coverage > max_corr:
        raise RefreshError(f'coverage p95 {coverage:.3f} m exceeds prior_map.max_correspondence_distance '
                           f'{max_corr} m; rerun with a smaller --spacing. Staged output kept at {staged}')

    # 先完成生成与校验再替换；替换失败时还原旧包，保证默认位置始终是完整目录。
    backup = work / 'previous.rm27'
    if bundle.exists():
        shutil.move(str(bundle), str(backup))
    try:
        shutil.move(str(staged), str(bundle))
    except BaseException:
        if bundle.exists():
            shutil.rmtree(bundle)
        if backup.exists():
            shutil.move(str(backup), str(bundle))
        raise
    os.chmod(bundle, 0o755)
    remaining = stale_reasons(bundle, load_manifest(bundle), grid, pcd, transform)
    if remaining:
        raise RefreshError('regenerated bundle still inconsistent: ' + '; '.join(remaining))

    summary = {
        'time': stamp, 'grid': str(grid), 'grid_image_sha256': digest(grid_image(grid)),
        'pcd': str(pcd), 'bundle': str(bundle), 'map_from_pcd': transform,
        'params_files': [str(p) for p, _, _ in runtime], 'generator_parameters': used,
        'previous_views': len(previous['views']) if previous else None,
        'previous_coverage': previous.get('coverage') if previous else None,
        'previous_backup': str(backup) if backup.exists() else None,
        'stale_reasons': reasons, 'report': report,
    }
    (work / 'refresh_summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    print(f'[done] views {summary["previous_views"]} -> {report["views"]}, coverage {report["coverage"]}')
    print(f'[done] previous bundle and summary: {work}')
    print(f'[review] inspect {bundle / "alignment.png"} (red: PCD, blue: recovery views)')
    return 'updated'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_argument_group('map selection (default: every grid+PCD pair in both deployments)')
    source.add_argument('--deploy', choices=DEPLOYS,
                        help='limit to one resource tree; also selects default params files')
    source.add_argument('--map-name', help='limit to one map basename (simulation: the nav_world key); '
                        'with --grid/--pcd it names the world profile and defaults to the PCD stem')
    source.add_argument('--grid', help='navigation map YAML outside the default layout (needs --pcd)')
    source.add_argument('--pcd', help='prior PCD outside the default layout, e.g. a physical prior_pcd_file')
    parser.add_argument('--bundle', help='bundle directory for a single map; default <pcd>.rm27 as used by rm27_backend')
    parser.add_argument('--params-file', action='append',
                        help='backend params YAML to check prior_map.transform against; repeatable. '
                             'Default: config/<deploy>/{nav2,minco}_params.yaml')
    parser.add_argument('--map-from-pcd', type=float, nargs=6,
                        help='map<-PCD xyz rpy; normally taken from the runtime prior_map.transform')
    parser.add_argument('--spacing', type=float, help='override view spacing in metres (lower raises coverage)')
    parser.add_argument('--alignment-pairs', help='override CSV of surveyed pcd/map control points')
    parser.add_argument('--check', action='store_true', help='only report; exit 1 when any bundle is stale')
    parser.add_argument('--force', action='store_true', help='regenerate even if bundles are up to date')
    parser.add_argument('--no-build', action='store_true', help='skip colcon rebuild of launch_bringup')
    parser.add_argument('--backup-root', default=str(REPO / 'docs' / 'validation' / 'relocalization_bundles'),
                        help='where previous bundles and reports are kept (docs/ is git-ignored)')
    parser.add_argument('--ros-setup', default=f'/opt/ros/{os.environ.get("ROS_DISTRO", "jazzy")}/setup.bash')
    args = parser.parse_args(argv)
    sys.stdout.reconfigure(line_buffering=True)  # 与 colcon 子进程输出保持先后顺序。

    try:
        targets = resolve_targets(args)
    except RefreshError as error:
        print(f'[error] {error}', file=sys.stderr)
        return 2
    results = {}
    for target in targets:
        label = f'{target[0] or "custom"}/{target[1]}'
        print(f'\n===== {label}')
        try:
            results[label] = (refresh_one(target, args), target[4])
        except RefreshError as error:
            print(f'[error] {label}: {error}', file=sys.stderr)
            results[label] = ('error', target[4])

    updated = [bundle for status, bundle in results.values() if status == 'updated']
    if updated and not args.no_build:
        try:
            for installed in rebuild_install(updated, args.ros_setup):
                print(f'[done] install verified: {installed}')
        except (RefreshError, subprocess.CalledProcessError) as error:
            print(f'[error] install: {error}', file=sys.stderr)
            results['install'] = ('error', None)

    print('\n===== summary')
    for label, (status, _) in results.items():
        print(f'{status:8s} {label}')
    if updated:
        print('[next] source install/setup.bash in every terminal before ros2 launch')
    if any(status == 'error' for status, _ in results.values()):
        return 2
    return 1 if any(status == 'stale' for status, _ in results.values()) else 0


if __name__ == '__main__':
    sys.exit(main())
