"""After-backup parallelism: zero translation, near-wall fit, bounded sweep."""
import math
import random
from types import SimpleNamespace as S
from unittest.mock import Mock

import pytest
import rclpy

from docking.control import straight_entry_path, StraightEntryPath
from docking.final_alignment import FinalDockAlignment, final_rotation_clearance
from docking.dock_turn_backup import DockTurnBackup
from docking.safety import DockingExitCode
from docking.lidar_alignment import LidarPlaneAligner
from test_backup_entry_completion import simulation  # noqa: F401
from test_backup_initial_heading import sync_initial_pose


def terminal(simulation, degrees=1.5):
    motion, state = simulation
    state.gap, state.yaw = .020, math.radians(degrees)
    sync_initial_pose(motion, state)
    heading = -state.yaw
    path = straight_entry_path([(0.,.54,heading)]*5,.02,.22,.02,
                               math.radians(3),-.2295,.54,.01,heading)
    assert path is not None
    motion.completed_backup_corridor = dict(
        path=path, origin=(0.,0.), yaw=state.yaw, progress=0., uncertainty=0.,
        gyro=state.yaw, heading=heading, xy=(0.,0.))
    motion.lidar.snapshot = lambda: S(
        sequence=motion.lidar.sequence, received_at=state.now,
        scan=S(header=S(stamp=motion.node.get_clock().now().to_msg())))
    stage = FinalDockAlignment(motion.node, motion, motion.lidar, None)
    stage.estimate = lambda _: (-state.yaw, -.2295-state.gap-state.x)
    return stage, motion, state


@pytest.mark.parametrize('degrees', [-2., -1., 0., 1., 2.])
def test_only_after_backup_turns_in_place_and_confirms_parallel(simulation, degrees):
    stage, motion, state = terminal(simulation, degrees)
    stage.run()
    assert state.linear == state.angular == 0
    assert all(v==0 for _,_,_,v,_ in state.sent)
    assert all(abs(w)<=.025+1e-12 for _,_,_,_,w in state.sent)
    assert abs(state.yaw) <= math.radians(.5)
    assert state.now-10 < 4.
    assert 'Final parallel alignment complete' in str(motion.node.get_logger().info.call_args_list)
    turns = [math.copysign(1,w) for _,_,_,_,w in state.sent if w]
    assert len(set(turns)) <= 1  # No back-and-forth polishing.
    if degrees==0:
        assert not turns


@pytest.mark.parametrize('fault', ['no_corridor', 'no_plane', 'side', 'wall', 'odom',
                                 'scan', 'imu', 'cancel'])
def test_unavailable_or_tight_final_polish_never_commands_motion(simulation, fault):
    stage, motion, state = terminal(simulation)
    if fault=='no_corridor': motion.completed_backup_corridor=None
    elif fault=='no_plane': stage.estimate=lambda _:None
    elif fault=='side':
        motion.completed_backup_corridor['path'] = StraightEntryPath(
            ((.035,.54,-state.yaw),)*5,-state.yaw,.53,.22,.02,math.radians(3))
    elif fault=='wall': stage.estimate=lambda _:(-state.yaw,-.231)
    elif fault=='odom': motion.odom_is_fresh=lambda:False
    elif fault=='scan': motion.lidar.snapshot=lambda:None
    elif fault=='imu': motion.imu_is_fresh=lambda:False
    else: motion.should_stop=lambda:True
    stage.run()
    assert all(v==w==0 for _,_,_,v,w in state.sent)


@pytest.mark.parametrize('fault', ['imu', 'odom', 'plane_jump', 'cancel', 'stalled_chassis'])
def test_terminal_fault_stops_without_resuming_reverse(simulation, fault):
    stage, motion, state = terminal(simulation,2.)
    original=stage.estimate
    if fault=='imu':motion.imu_is_fresh=lambda:state.now<11.2
    elif fault=='odom':motion.odom_is_fresh=lambda:state.now<11.2
    elif fault=='cancel':motion.should_stop=lambda:state.now>=11.2
    elif fault=='plane_jump':stage.estimate=lambda s:(
        (-state.yaw+math.radians(1),-.2495) if state.now>11.2 else original(s))
    else:state.yaw_response=lambda _:0.
    stage.run()
    assert state.linear==state.angular==0
    assert all(v==0 for _,_,_,v,_ in state.sent)
    assert state.now-10<=4.05
    if fault!='stalled_chassis':
        assert state.now<=11.3
        assert any(w for _,_,_,_,w in state.sent)


@pytest.mark.parametrize('degrees', [-2., 0., 2.])
def test_terminal_fit_sees_eight_cm_panel_without_changing_regular_settings(simulation,degrees):
    motion,state=simulation
    LidarPlaneAligner.declare_parameters(motion.node)
    error=math.radians(degrees)
    wall=-.2495
    points=[S(x=wall*math.cos(error)-y*math.sin(error),
              y=wall*math.sin(error)+y*math.cos(error))
            for y in [(-.12+i*.0024) for i in range(101)]]
    points += [S(x=-.6,y=.3)]*10  # Excluded by the near-panel depth crop.
    calls=[]
    motion.lidar.project=lambda *args:(calls.append(args) or points)
    aligner=LidarPlaneAligner(motion.node,motion,motion.lidar)
    stage=FinalDockAlignment(motion.node,motion,motion.lidar,aligner)
    before=dict(motion.node.parameters)
    rng=random.getstate()
    try:
        random.seed(42)
        result=stage.estimate(S())
    finally:random.setstate(rng)
    assert result is not None
    assert result[0]==pytest.approx(error,abs=1e-6)
    assert result[1]==pytest.approx(wall,abs=1e-6)
    assert calls[0][3:]==(.05,.5)
    assert motion.node.parameters==before


@pytest.mark.parametrize('degrees', [-1.5,1.5])
def test_every_sampled_pivot_and_body_corner_fits_certified_terminal_sweep(simulation,degrees):
    _,motion,state=terminal(simulation,degrees)
    context=motion.completed_backup_corridor
    error=-state.yaw
    assert final_rotation_clearance(context,(0.,0.),state.yaw,state.yaw,error,-.2495)
    for pivot in (0.,.05,.10,.15,.20):
        for i in range(101):
            turn=error*i/100
            x=pivot*(math.cos(state.yaw)-math.cos(state.yaw+turn))
            y=pivot*(math.sin(state.yaw)-math.sin(state.yaw+turn))
            reverse=-x*math.cos(state.yaw)-y*math.sin(state.yaw)
            left=-x*math.sin(state.yaw)+y*math.cos(state.yaw)
            assert context['path'].clearance(error-turn,.2*abs(turn),0.,.002,
                    displacement=(reverse,left)) >= .02
            for bx in (-.2295,.2295):
                for by in (-.22,.22):
                    gap=pivot*math.cos(error)+(bx-pivot)*math.cos(error-turn)+by*math.sin(error-turn)+.2495
                    assert gap>=.005


@pytest.mark.parametrize('backup_ok,enabled', [(True,True),(True,False),(False,True)])
def test_final_step_is_called_only_after_successful_backup(monkeypatch,backup_ok,enabled):
    events=[]
    parameters=dict(total_timeout_sec=120.,development_test_mode=True,manage_stack=False,
                    use_lidar_alignment=True,use_lidar_backup=True,use_final_lidar_alignment=enabled)
    motion=S(wait_for_odom=lambda:True,
             spin_180=lambda:(events.append('spin') or True),
             recenter_after_spin=lambda:(events.append('recenter') or True),
             backup=lambda:(events.append('backup') or backup_ok))
    node=S(get_parameter=lambda name:S(value=parameters[name]),get_logger=lambda:Mock(),
           charging=S(wait_for_existing_charge=lambda:False),motion=motion,
           should_stop=lambda:False,_wait_for_base_transform=lambda:True,
           _wait_for_docking_lidar=lambda:True,_wait_for_detected_dock_pose=lambda:True,
           _approach_tag_centerline=lambda:(events.append('approach') or True),
           _failure_code=lambda code:code,lidar=S(),lidar_aligner=S())
    monkeypatch.setattr('docking.dock_turn_backup.FinalDockAlignment',
                        lambda *args:S(run=lambda:events.append('final')))
    result=DockTurnBackup.run(node)
    assert result == (DockingExitCode.SUCCESS if backup_ok else DockingExitCode.DOCKING_FAILED)
    assert events == ['approach','spin','recenter','backup']+(['final'] if backup_ok and enabled else [])


def test_terminal_overshoot_does_not_reverse_or_claim_alignment(simulation,monkeypatch):
    stage,motion,state=terminal(simulation,2.)
    original=rclpy.spin_once
    injected=False

    def spin(node,timeout_sec):
        nonlocal injected
        jump=not injected and state.now>=11.0 and state.angular!=0
        if jump:
            state.yaw=-math.radians(.7)
            injected=True
        original(node,timeout_sec)
        if jump:motion.lidar.sequence+=100

    monkeypatch.setattr(rclpy,'spin_once',spin)
    stage.run()
    assert injected
    assert state.angular==state.linear==0
    assert all(w<=0 for _,_,_,_,w in state.sent)
    assert not any('Final parallel alignment complete:' in c.args[0]
                   for c in motion.node.get_logger().info.call_args_list)
