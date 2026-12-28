################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Geometric, gate and overlay tests using the surveyed car."""

from pathlib import Path

import cv2 as cv
import numpy as np
from oasis_perception.train.flow import Fix
from oasis_perception.train.flow import Flow
from oasis_perception.train.flow import motion
from oasis_perception.train.panels import Panels
from oasis_perception.train.panels import evidence
from oasis_perception.train.panels import panel_edges
from oasis_perception.train.registration import Registration
from oasis_perception.train.registration import camera_pose
from oasis_perception.train.registration import project
from oasis_perception.train.renderer import CarRenderer
from oasis_perception.train.renderer import draw_person
from oasis_perception.train.renderer import draw_tags
from oasis_perception.train.station import Station
from oasis_perception.train.timing import Consensus
from oasis_perception.train.track import Track
from oasis_perception.train.track import View


def rig() -> Registration:
    return Registration(Path(__file__).parents[1] / "config/boxcar.npz", track())


def track() -> Track:
    return Track(Path(__file__).parents[1] / "config/track.npz")


def test_route_closes_and_preserves_supports_and_table_steps() -> None:
    rail: Track = track()
    assert len(rail.along) == 79
    np.testing.assert_allclose(rail.joints[0], rail.joints[-1])
    np.testing.assert_allclose(
        rail.contacts(rail.along),
        rail.running_surface + rail.contact_residual,
        atol=1e-8,
    )
    np.testing.assert_allclose(rail.joints[1], [128, 180, 9.6])
    np.testing.assert_allclose(rail.joints[:6, 2], [9.6] * 5 + [3.2])
    np.testing.assert_allclose(rail.joints[52:56, 2], 3.2)
    np.testing.assert_allclose(rail.joints[56:68, 2], 0.0)
    np.testing.assert_allclose(rail.joints[68:77, 2], 3.2)
    np.testing.assert_allclose(rail.pose(0), rail.pose(rail.length))
    np.testing.assert_allclose(rail.pose(128)[:3, 3], [128, 180, 19.2])
    np.testing.assert_array_equal(rail.tabletop(0), np.eye(4))
    assert rail.pose(384)[2, 0] < rail.pose(256)[2, 0] == rail.pose(128)[2, 0]
    assert np.all(np.linalg.eigvalsh(rail.covariance) > 0)
    np.testing.assert_allclose(rail.covariance[0], rail.covariance[-1])
    r: np.ndarray = rail.poses(rail.along)[:, :3, :3]
    np.testing.assert_allclose(np.linalg.det(r), 1.0, atol=1e-7)


def test_far_bend_registration_with_the_same_rear_contact() -> None:
    """December 19 pair, 13.3 ms apart, before any visual offset."""
    rail: Track = track()
    # Falcon optical from the archived survey in mm at exposure 1797741207211156568
    falcon: np.ndarray = np.array(
        [
            [0.071739, -0.997402, 0.006563, 230.874],
            [-0.176151, -0.019146, -0.984177, 16.264],
            [0.981746, 0.069447, -0.177066, 438.279],
            [0, 0, 0, 1],
        ]
    )
    k: np.ndarray = np.array([[690.066, 0, 959.645], [0, 688.534, 550.790], [0, 0, 1]])
    # Hallway optical from its reference mount at 1797741207224449258
    shift: np.ndarray = np.array(
        [
            [0.999993, -0.002293, -0.002831, 1.674],
            [0.002286, 0.999994, -0.002647, 2.038],
            [0.002837, 0.002641, 0.999992, -2.066],
            [0, 0, 0, 1],
        ]
    )
    # Rear axle fit at the parked bend. Check the two ends of the roof
    # in both views and the contact height in the distant Falcon view.
    s: float = 4009.0
    contacts: np.ndarray = np.array([[0, 0, 0], [160, 0, 0]])
    roof: np.ndarray = np.array([[-1, -16, 120], [159, 16, 120]])
    pixels: np.ndarray = project(
        falcon @ np.linalg.inv(rail.from_survey) @ rail.pose(s),
        k,
        np.vstack((roof, contacts)),
    )
    np.testing.assert_allclose(
        pixels, [[1010, 519], [994, 519], [1010, 536], [995, 536]], atol=2
    )
    roof = np.array([[-1, 16, 123.2], [159, -16, 123.2]])
    body: np.ndarray = shift @ rail.hallway @ rail.poses(np.array([s]))[0]
    np.testing.assert_allclose(
        project(body, rail.k, roof), [[347, 646], [232, 677]], atol=4
    )


def test_dim_stripe_confirmation_and_two_sided_edge_score() -> None:
    # A dim yellow panel with an independently visible dark band
    pixels: np.ndarray = np.zeros((1, 12, 12, 2), np.float32)
    pixels[0, :, :, 0] = np.linspace(10, 98, 12)[:, None]
    pixels[0, :, :, 1] = np.arange(12)
    image: np.ndarray = np.zeros((14, 110, 3), np.uint8)
    image[:9, 6:104] = (17, 32, 56)
    span: np.ndarray = np.array([18.0])
    assert not evidence(image, pixels, span, confirm=True).any()
    image[3:6] = 18
    assert evidence(image, pixels, span)[0] < 0.46
    assert evidence(image, pixels, span, confirm=True)[0] > 0.46
    assert panel_edges(image, pixels)[0] > 0
    image[6:9, :6] = (17, 32, 56)
    assert panel_edges(image, pixels)[0] == 0


def test_any_camera_can_correct_from_one_exposure() -> None:
    rail: Track = track()
    ns: int = 1_797_879_865_222_436_217
    for name, mask in (("station", 1), ("hallway", 2), ("falcon", 4), ("desk", 16)):
        gate: Consensus = Consensus(rail)
        gate.update(name, ns, Fix(130, 2))
        assert gate.match(ns, ns - 1) is None
        assert gate.match(ns, ns + 333_000_001) is None
        trace: dict = {}
        fix: Fix | None = gate.match(ns, ns + 333_000_000, trace)
        assert fix == Fix(130, 2, cameras=mask)
        assert gate.epoch == ns
        assert trace["position_mask"] == mask and trace["velocity_mask"] == 0
        assert trace["weights"][0]["source_ns"] == ns
        assert trace["weights"][0]["position"] == 1
        assert gate.match(ns, ns + 333_000_000) is None
        gate.update(name, ns + 1, None)
        assert gate.match(ns + 1, ns + 2) is None


def test_station_does_not_need_a_distant_match() -> None:
    gate: Consensus = Consensus(track())
    ns: int = 2_000_000_000
    gate.update("hallway", ns, Fix(4000, 13))
    gate.update("station", ns, Fix(130, 2))
    assert gate.match(ns, ns) == Fix(130, 2, cameras=1)
    assert gate.used == {1: ns}
    gate.update("station", ns + 1, None)
    assert gate.match(ns + 1, ns + 1) is None


def test_direct_station_fix_is_local_and_current() -> None:
    rail: Track = track()
    gate: Consensus = Consensus(rail)
    ns: int = 2_000_000_000
    gate.update("station", ns, Fix(4000, 2))
    assert gate.match(ns, ns) is None
    gate.update("station", ns + 1, Fix(130, 2))
    gate.update("station", ns + 2, Fix(rail.length - 116, 5))
    assert gate.match(ns + 1, ns + 2) is None
    assert gate.match(ns + 3, ns + 3) is None
    fix: Fix | None = gate.match(ns + 2, ns + 3)
    assert fix and fix.cameras == 1 and fix.s == rail.length - 116


def test_prefer_agreeing_views_across_the_seam() -> None:
    from itertools import combinations

    rail: Track = track()
    t: int = 2_000_000_000
    for a, b in combinations(("station", "hallway", "falcon", "desk"), 2):
        gate: Consensus = Consensus(rail)
        gate.update(a, t, Fix(rail.length - 1, 2))
        gate.update(a, t, Fix(0.0, 2))
        gate.update(b, t, Fix(1, 2))
        pair = gate.match(t, t + 90_000_000)
        assert pair is not None and abs(rail.delta(pair.s, 0)) < 0.01
        assert gate.match(t, t - 1) is None
        assert gate.match(t, t + 467_000_000) is None
        assert gate.match(t + 101_000_000, t + 110_000_000) is None
        gate.update(b, t + 10, None)
        gate.update(b, t + 5, Fix(1, 2))
        assert gate.match(t, t + 30) is None
        gate.update(b, t + 15, Fix(500.0, 2))
        assert gate.match(t, t + 30) is None


def test_optical_flow_follows_translation_and_smooths_stationary_noise() -> None:
    rng: np.random.Generator = np.random.default_rng(10)
    before: np.ndarray = rng.integers(0, 255, (190, 300), np.uint8)
    hull: np.ndarray = np.array([[100, 60], [200, 60], [200, 135], [100, 135]])
    step = motion(before, np.roll(before, 4, axis=1), hull)
    assert step is not None
    np.testing.assert_allclose(step, [4.0, 0.0], atol=0.15)
    blank: np.ndarray = np.zeros_like(before)
    assert motion(blank, blank, hull) is None
    rail: Track = track()
    view: View = View(rig().station, rig().station_k, rig().station_d)
    smooth: Flow = Flow(rail)
    frame: np.ndarray = rng.integers(0, 255, (480, 640, 3), np.uint8)
    smooth.update(1, frame, view, Fix(128, 1))
    assert abs(smooth.update(70_000_000, frame, view, Fix(130, 1)).s - 128) < 0.6
    smooth.reset()
    assert smooth.update(90_000_000, frame, view, Fix(130, 1)).s == 130
    assert smooth.update(490_000_000, frame, view, Fix(128, 1)).s == 128


def test_survey_recovers_camera_from_one_or_more_prints() -> None:
    survey: Registration = rig()
    k: np.ndarray = np.array([[690.0, 0, 960], [0, 689.0, 550], [0, 0, 1]])
    camera: np.ndarray = np.eye(4)
    camera[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    camera[:3, 3] = [380, 39.6, 1372]
    points: dict[int, np.ndarray] = {
        i: project(camera, k, survey.optical_tags[i]) for i in [0, 2, 3, 4, 7]
    }
    estimated = survey.fit({("tag36h11", i): q for i, q in points.items()}, k)
    assert estimated is not None
    np.testing.assert_allclose(camera, estimated, atol=1e-4)
    single: np.ndarray | None = survey.fit({("tag36h11", 0): points[0]}, k)
    assert single is not None
    np.testing.assert_allclose(single, camera, atol=1e-4)
    points[0] += 35
    trace: dict = {}
    estimated = survey.fit({("tag36h11", i): q for i, q in points.items()}, k, trace)
    assert estimated is not None
    np.testing.assert_allclose(estimated, camera, atol=1e-4)
    np.testing.assert_array_equal(trace["inliers"], [False, True, True, True])
    del points[0]
    estimated = survey.fit({("tag36h11", i): q for i, q in points.items()}, k)
    assert estimated is not None
    np.testing.assert_allclose(estimated, camera, atol=1e-4)
    del points[2]
    estimated = survey.fit({("tag36h11", i): q for i, q in points.items()}, k)
    assert estimated is not None
    np.testing.assert_allclose(estimated, camera, atol=1e-4)


def test_distant_print_does_not_shift_joint_at_station() -> None:
    """Falcon HD exposure 1798269401763935026, in pixel centers."""
    survey: Registration = rig()
    k: np.ndarray = np.array(
        [[690.06562547, 0, 959.6446237], [0, 688.53412704, 550.78955965], [0, 0, 1]]
    )
    points: dict[int, np.ndarray] = {
        0: np.array(
            [
                [1318.529, 661.523],
                [1416.438, 755.811],
                [1449.441, 461.574],
                [1338.158, 449.664],
            ]
        ),
        2: np.array(
            [
                [1033.170, 491.457],
                [1053.167, 491.224],
                [1053.172, 471.145],
                [1032.766, 471.212],
            ]
        ),
        3: np.array(
            [
                [845.141, 498.116],
                [863.522, 498.649],
                [864.099, 478.720],
                [844.856, 478.063],
            ]
        ),
        4: np.array(
            [
                [445.528, 357.152],
                [478.951, 364.160],
                [477.154, 327.104],
                [442.798, 317.692],
            ]
        ),
    }
    trace: dict = {}
    full: np.ndarray | None = survey.fit(
        {("tag36h11", i): q for i, q in points.items()}, k, trace
    )
    assert full is not None
    assert trace["inliers"].all()
    del points[2]
    partial: np.ndarray | None = survey.fit(
        {("tag36h11", i): q for i, q in points.items()}, k
    )
    assert partial is not None
    joint: np.ndarray = track().pose(128)[:3, 3].reshape(1, 3)
    np.testing.assert_allclose(
        project(full, k, joint), project(partial, k, joint), atol=2
    )


def test_falcon_registration_recovers_one_inconsistent_print() -> None:
    """Replay Falcon exposure 1797817234083640951 on the rectified HD grid."""
    survey: Registration = rig()
    k: np.ndarray = np.array(
        [[690.06562547, 0, 959.6446237], [0, 688.53412704, 550.78955965], [0, 0, 1]]
    )
    # Pixel centers in decoded corner order. Two corners of 7 pull one
    # corner of tag 0 just outside the five-pixel gate in the initial fit.
    points: dict[int, np.ndarray] = {
        0: np.array(
            [[1271.48, 654.70], [1373.15, 740.56], [1402.41, 463.24], [1288.83, 451.84]]
        ),
        3: np.array(
            [[777.93, 499.98], [797.29, 500.42], [797.52, 480.14], [777.17, 479.54]]
        ),
        4: np.array(
            [[334.93, 348.60], [374.48, 357.05], [371.69, 316.75], [331.47, 305.69]]
        ),
        7: np.array(
            [[1000.50, 487.08], [1026.12, 486.92], [1026.12, 455.58], [1001.64, 456.71]]
        ),
    }
    trace: dict = {}
    camera: np.ndarray | None = survey.fit(
        {("tag36h11", i): q for i, q in points.items()}, k, trace
    )
    assert camera is not None
    assert trace["ids"] == [0, 3, 4]
    pair: np.ndarray | None = survey.fit(
        {("tag36h11", i): points[i] for i in (0, 3, 7)}, k, trace
    )
    assert pair is not None
    assert trace["ids"] == [0, 3]
    assert trace["camera_covariance_si"].shape == (6, 6)

    # As a fixed print this would admit both {0,3,4} and {3,4,6}.
    # Neither solution gets priority, even when one contains tag 0.
    fixed: np.ndarray = survey.optical_tags.copy()
    fixed[6] = fixed[7]
    points[6] = points.pop(7)
    assert camera_pose(fixed, points, k) is None
    # Displace one corner to leave a unique three-print solution
    points[6][0, 0] += 25
    camera = camera_pose(fixed, points, k, trace)
    assert camera is not None
    np.testing.assert_array_equal(trace["inliers"], [True, True, True, False])
    errors: np.ndarray = np.stack(
        [project(camera, k, fixed[i]) - q for i, q in points.items()]
    )
    np.testing.assert_allclose(trace["corner_error_px"], errors, atol=1e-6)
    assert np.linalg.norm(errors[:3], axis=2).max() < 3
    assert np.linalg.norm(errors[3], axis=1).max() > 6

    # A second bad print leaves only a pair, regardless of ID.
    points[3][0, 0] += 25
    assert camera_pose(fixed, points, k) is None
    points[3][0, 0] -= 25
    points[0][1, 1] += 25
    assert camera_pose(fixed, points, k) is None


def test_reject_blank_and_stripe_only_station() -> None:
    survey: Registration = rig()
    blank: np.ndarray = np.zeros((480, 640), np.uint8)
    assert survey.locate(blank) is None
    assert survey.locate(blank[:240]) is None
    # Render the station panel on a synthetic sampling lattice
    h, w = survey.side.shape
    x, y = np.meshgrid(np.arange(w + 4 * survey.margin), np.arange(h))
    survey.side_uv = np.stack([x, y], axis=-1)
    blank[:h, 90 : 90 + w] = survey.side.mean(axis=1, keepdims=True)
    assert survey.locate(blank) is None
    blank[:h, 90 : 90 + w] = survey.side
    car = survey.locate(blank)
    assert car is not None and car == 10.0


def station_frame(
    survey: Registration, rail: Track, travel: float, panel: np.ndarray
) -> np.ndarray:
    """Trace raw pixel rays to the near wall in the boxcar frame."""
    y, x = np.mgrid[180:394, 0:640]
    pixels: np.ndarray = np.column_stack((x.ravel(), y.ravel())).astype(float)
    rays: np.ndarray = cv.undistortPoints(
        pixels, survey.station_k, survey.station_d
    ).reshape(-1, 2)
    pose: np.ndarray = rail.poses(np.array([rail.along[1] + travel]))[0]
    camera: np.ndarray = np.linalg.inv(survey.station @ pose)
    direction: np.ndarray = (
        np.column_stack((rays, np.ones(len(rays)))) @ camera[:3, :3].T
    )
    # Side at Y = 16 mm. Reference starts at X = 157, Z = 118 mm at 2 px/mm.
    wall: np.ndarray = (
        camera[:3, 3] + direction * (16 - camera[1, 3]) / direction[:, 1:2]
    )
    uv: np.ndarray = (np.array([157, 118]) - wall[:, [0, 2]]) * 2
    frame: np.ndarray = np.full((480, 640), 12, np.uint8)
    frame[180:394] = cv.remap(
        panel,
        uv[:, 0].reshape(x.shape).astype(np.float32),
        uv[:, 1].reshape(x.shape).astype(np.float32),
        cv.INTER_LINEAR,
        borderValue=12,
    )
    return frame


def test_station_clipped_side_at_either_edge() -> None:
    survey: Registration = rig()
    rail: Track = track()
    station: Station = Station(rail, survey)
    # The right edge wraps behind J0. Only about 14% of the measured
    # side fits in the two most distant exposures.
    for travel in (-242, -199, -128, -80, -58, 44, 64, 120, 181, 208):
        frame: np.ndarray = station_frame(survey, rail, travel, survey.side)
        found: Fix | None = station.locate(frame)
        assert found is not None
        assert 0 <= found.s < rail.length
        assert abs(rail.delta(found.s, rail.along[1] + travel)) <= 2
        # A level body at +44 now fits the complete central template
        if travel == 44:
            assert found.sigma == 0.7
        else:
            assert found.sigma > 0.7
    full: Fix | None = station.locate(station_frame(survey, rail, 0, survey.side))
    assert full is not None and full.sigma == 0.7
    assert abs(full.s - rail.along[1]) <= 1


def test_station_height_residual_in_dim_light() -> None:
    survey: Registration = rig()
    rail: Track = track()
    station: Station = Station(rail, survey)
    rng: np.random.Generator = np.random.default_rng(23)
    # The right-edge stop put the stripe 4 px above the survey. Near J1
    # it was 4 px below. Earlier moving passes reached 20 px below.
    for travel, dy in [(-208, -4), (4, 4), (196, 20), (-236, 14), (170, -9)]:
        raw: np.ndarray = station_frame(survey, rail, travel, survey.side)
        shifted: np.ndarray = np.roll(raw, dy, axis=0)
        assert station.locate(shifted) is not None
        # Attenuate the red reference to the observed dim range and add
        # four levels RMS of noise. Green still carries the stripe.
        image: np.ndarray = shifted[:, :, None] * np.array([0.1, 0.36, 0.42])
        image = np.clip(image + rng.normal(0, 4, image.shape), 0, 255).astype(np.uint8)
        found: Fix | None = station.locate(image)
        assert found is not None
        assert abs(rail.delta(found.s, rail.along[1] + travel)) <= 2
        # An empty frame after a good edge cannot inherit a detection
        assert station.locate(np.zeros_like(image)) is None


def test_station_vertical_search_rejects_false_edges() -> None:
    survey: Registration = rig()
    rail: Track = track()
    station: Station = Station(rail, survey)
    # Two convincing but mutually exclusive ends at different heights
    left: np.ndarray = np.roll(
        station_frame(survey, rail, 180, survey.side), 16, axis=0
    )
    right: np.ndarray = np.roll(
        station_frame(survey, rail, -208, survey.side), -4, axis=0
    )
    left[:, 320:] = right[:, 320:]
    assert station.locate(left) is None
    stripes: np.ndarray = np.broadcast_to(
        survey.side.mean(1, keepdims=True).astype(np.uint8), survey.side.shape
    )
    for travel in (-208, 180):
        raw: np.ndarray = station_frame(survey, rail, travel, stripes)
        assert station.locate(np.roll(raw, 12, axis=0)) is None


def test_station_rejects_stripes_slivers_and_competing_edges() -> None:
    survey: Registration = rig()
    rail: Track = track()
    station: Station = Station(rail, survey)
    stripes: np.ndarray = np.broadcast_to(
        survey.side.mean(1, keepdims=True).astype(np.uint8), survey.side.shape
    )
    for travel in (-224, 180, 208):
        assert station.locate(station_frame(survey, rail, travel, stripes)) is None
    for travel in (-260, 228):
        assert station.locate(station_frame(survey, rail, travel, survey.side)) is None
    left: np.ndarray = station_frame(survey, rail, 180, survey.side)
    right: np.ndarray = station_frame(survey, rail, -200, survey.side)
    left[:, 320:] = right[:, 320:]
    assert station.locate(left) is None
    assert station.locate(np.zeros_like(left)) is None
    assert station.locate(right[:, :600]) is None


def test_falcon_rejects_missing_car_and_draws_all_layers() -> None:
    survey: Registration = rig()
    camera: np.ndarray = np.eye(4)
    camera[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    camera[:3, 3] = [0, 100, 900]
    image: np.ndarray = np.zeros((540, 960, 3), np.uint8)
    k: np.ndarray = np.array([[500.0, 0, 480], [0, 500.0, 270], [0, 0, 1]])
    panels: Panels = Panels(track(), survey)
    assert panels.confirm(image, View(camera, k), Fix(128, 0.7)) is None
    assert panels.locate(np.zeros((1080, 1920, 3), np.uint8)) is None
    CarRenderer().draw(image, camera, k)
    assert np.any(image[200:340, 460:500])
    assert not np.any(image[:100])
    draw_tags(image, {0: np.array([[35, 90], [90, 90], [90, 35], [35, 35]])})
    assert image[92, 35].any()
    for x in (0.2, 0.8):
        draw_person(
            image,
            [
                np.full((33, 2), [x, 0.5]),
                np.empty((0, 2)),
                np.empty((0, 2)),
                np.empty((0, 2)),
            ],
        )
        assert image[270, int(x * 960)].any()
    assert cv.countNonZero(image[:10, :10, 0]) == 0


def test_purple_station_frame_triggers_even_with_live_falcon() -> None:
    from unittest.mock import patch

    import rclpy
    from oasis_perception.nodes import train_observer as node
    from sensor_msgs.msg import CameraInfo
    from sensor_msgs.msg import Image

    from oasis_msgs.msg import BoxcarEstimate

    share: Path = Path(__file__).parents[1]
    with patch.object(
        node, "get_package_share_directory", return_value=str(share)
    ), rclpy.init(args=[]):
        observer: node.TrainObserver = node.TrainObserver()
        try:
            survey: Registration = observer.rig
            raw: np.ndarray = station_frame(survey, observer.track, 2, survey.side)
            # The NoIR exposure put the stripe 12 px low, with blue and red
            # both stronger than green. Preserve the wall detail in luma.
            purple: np.ndarray = np.roll(raw, 12, axis=0)[:, :, None] * np.array(
                [0.9, 0.35, 0.8]
            )
            ns: int = observer.get_clock().now().nanoseconds
            observer.last = ns
            info: CameraInfo = CameraInfo(
                width=640,
                height=480,
                distortion_model="plumb_bob",
                k=survey.station_k.ravel().tolist(),
                d=survey.station_d.ravel().tolist(),
            )
            info.header.frame_id = "camera"
            info.header.stamp.sec, info.header.stamp.nanosec = divmod(ns, 10**9)
            frame: Image = Image(
                header=info.header,
                height=480,
                width=640,
                step=1920,
                encoding="bgr8",
                data=purple.astype(np.uint8).tobytes(),
            )
            with patch.object(observer.observations, "publish") as emit:
                observer.input_frame("station", frame)
                emit.assert_not_called()
                observer.input_frame("station", info)
                emit.assert_called_once()
                message: BoxcarEstimate = emit.call_args.args[0]
                assert (
                    message.cameras == 1 and message.header.stamp == info.header.stamp
                )
                assert abs(message.position_m - 0.130) <= 0.002
                assert np.isclose(message.covariance[0], 0.002**2)
                assert message.covariance[3] < 0
                observer.input_frame("station", info)
                observer.input_frame("station", frame)
                emit.assert_called_once()
        finally:
            observer.destroy_node()


def test_ros_gate_blocks_broadcast_on_loss() -> None:
    from unittest.mock import patch

    import rclpy
    from oasis_perception.nodes import train_observer as node
    from std_msgs.msg import Header

    share: Path = Path(__file__).parents[1]
    # No executor or sensor traffic. Check the visual correction stream in isolation
    with patch.object(
        node, "get_package_share_directory", return_value=str(share)
    ), rclpy.init(args=[]):
        renderer: node.TrainObserver = node.TrainObserver()
        try:
            t: int = renderer.get_clock().now().nanoseconds
            with patch.object(renderer.observations, "publish") as emit:
                renderer.record("hallway", t, Fix(130, 32))
                assert renderer.output(Header(), t, source="hallway") is not None
                assert emit.call_args.args[0].cameras == 2
                renderer.record("falcon", t + 1, Fix(128, 6, 85.0, 25.0))
                assert renderer.output(Header(), t + 1, source="falcon") is not None
                assert emit.call_count == 2
                assert emit.call_args.args[0].cameras == 4
                assert np.isclose(emit.call_args.args[0].velocity_mps, 0.085)
                renderer.record("falcon", t + 2, None)
                assert renderer.output(Header(), t + 2, source="falcon") is None
                assert emit.call_count == 2
                renderer.record("desk", t + 3, Fix(128, 32))
                assert renderer.output(Header(), t + 3, source="desk") is not None
                assert emit.call_count == 3
                # Hallway corroborated visibility but supplied no new precision
                assert emit.call_args.args[0].cameras == 16
        finally:
            renderer.destroy_node()


def test_register_camera_before_hd_image_and_only_on_matching_stamp() -> None:
    from unittest.mock import patch

    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from oasis_perception.nodes import train_observer as node
    from sensor_msgs.msg import CameraInfo

    share: Path = Path(__file__).parents[1]
    with patch.object(
        node, "get_package_share_directory", return_value=str(share)
    ), rclpy.init(args=[]):
        observer: node.TrainObserver = node.TrainObserver()
        try:
            info: CameraInfo = CameraInfo(width=1920, height=1080)
            info.k = [690.0, 0.0, 960.0, 0.0, 690.0, 540.0, 0.0, 0.0, 1.0]
            info.header.frame_id = "camera_link"
            info.header.stamp.sec = 3
            info.header.stamp.nanosec = 42
            pose: PoseWithCovarianceStamped = PoseWithCovarianceStamped()
            pose.header.frame_id = "T0"
            pose.header.stamp.sec = 3
            pose.pose.pose.orientation.w = 1.0
            pose.pose.pose.position.x = 0.25
            observer.registration_input(pose)
            observer.registration_input(info)
            assert not observer.registered
            pose.header.stamp.nanosec = 42
            pose.header.frame_id = "world"
            observer.registration_input(pose)
            assert not observer.registered
            pose.header.frame_id = "T0"
            observer.registration_input(pose)
            observer.registration_input(info)
            assert not observer.images
            assert list(observer.registered) == [3_000_000_042]
            optical: np.ndarray | None = node.optical_transform(pose)
            assert optical is not None
            np.testing.assert_allclose(optical[:3, 3], [-250.0, 0.0, 0.0])
        finally:
            observer.destroy_node()


def test_delayed_falcon_rejects_stale_partner_and_conflicting_third() -> None:
    gate: Consensus = Consensus(track())
    sample: Fix = Fix(128, 1)
    t: int = 1_000_000_000
    gate.update("station", t, sample)
    gate.update("falcon", t, sample)
    gate.update("hallway", t, Fix(4000, 20))
    pair = gate.match(t, t)
    assert pair is not None and pair.s == 128
    assert gate.match(t, t + 510_000_000) is None
    gate.update("station", t + 450_000_000, sample)
    # The camera is live again and the selected exposure still usable,
    # but this exact pair already supplied the first correction
    assert gate.sample("station", t, t + 510_000_000) is not None
    assert gate.match(t, t + 510_000_000) is None
    assert gate.match(t, t + 651_000_000) is None
    gate.update("station", t + 470_000_000, None)
    assert gate.match(t, t + 510_000_000) is None


def test_attitude_noise_motion_loss_and_yaw_wrap() -> None:
    from oasis_perception.train.attitude import AttitudeFilter

    smooth: AttitudeFilter = AttitudeFilter()
    rng: np.random.Generator = np.random.default_rng(7)
    output: list[np.ndarray] = []
    t: int = 0
    for noise in rng.normal(0, np.deg2rad(0.45), (180, 3)):
        t += 70_000_000
        output.append(smooth.update(t, 0.0, cv.Rodrigues(noise)[0]))
    angles: np.ndarray = np.array([cv.Rodrigues(rot)[0].ravel() for rot in output[30:]])
    assert np.rad2deg(angles.std(axis=0)).max() < 0.2
    turn: np.ndarray = cv.Rodrigues(np.deg2rad([0.0, 0.0, 8.0]))[0]
    for _ in range(5):
        t += 70_000_000
        latest: np.ndarray = smooth.update(t, 0.0, turn)
    assert np.linalg.norm(cv.Rodrigues(latest.T @ turn)[0]) < np.deg2rad(1.1)
    np.testing.assert_allclose(smooth.update(t + 70_000_000, 5.0, np.eye(3)), np.eye(3))
    smooth.reset()
    for angle in (179.85, -179.85):
        t += 100_000_000
        wrapped: np.ndarray = smooth.update(
            t, 5.0, cv.Rodrigues(np.deg2rad([0.0, 0.0, angle]))[0]
        )
        assert wrapped[0, 0] < -0.99
    np.testing.assert_allclose(smooth.update(t + 600_000_000, 5.0, turn), turn)


def test_tag_uses_only_data_cells_and_preserves_printed_frame() -> None:
    from oasis_perception.train.renderer import TURQUOISE

    # ID 0, decoded bottom-left first. Check against the actual print.
    quad: np.ndarray = np.array([[64, 144], [144, 144], [144, 64], [64, 64]], float)
    ink: np.ndarray = np.random.default_rng(17).integers(
        15, 52, (180, 180, 3), np.uint8
    )
    image: np.ndarray = ink.copy()
    draw_tags(image, {0: quad})
    expected: np.ndarray = np.array(
        [
            [1, 1, 0, 1, 0, 1],
            [0, 1, 1, 1, 0, 1],
            [0, 1, 1, 0, 0, 0],
            [1, 0, 1, 0, 0, 0],
            [0, 1, 0, 1, 1, 0],
            [0, 0, 0, 1, 0, 0],
        ]
    )
    np.testing.assert_array_equal(image[79:134:10, 79:134:10, 0], 255 * expected)
    y, x = np.indices(image.shape[:2])
    radius: np.ndarray = np.maximum(abs(x - 104), abs(y - 104))
    border: np.ndarray = (radius > 30) & (radius <= 40)
    np.testing.assert_array_equal(image[border], ink[border])
    np.testing.assert_array_equal(image[104, 62], TURQUOISE)


def test_hallway_scan_follows_changed_optical_pose_in_raw_pixels() -> None:
    rail: Track = track()
    panels: Panels = Panels(rail, rig())
    first: np.ndarray = panels.grid[0]
    camera: np.ndarray = rail.hallway.copy()
    camera[0, 3] += 170.0
    camera[:3] = cv.Rodrigues(np.array([0.025, -0.085, 0.012]))[0] @ camera[:3]
    view: View = panels.register_hallway(camera)
    grid: np.ndarray = panels.grid[0]
    assert np.median(np.abs(grid[:, :, :, 0] - first[:, :, :, 0])) > 20
    assert view.d is not None
    image: np.ndarray = np.zeros((1080, 1920, 3), np.uint8)
    i: int = 110
    for start, stop, color in (
        (0, 3, (18, 200, 245)),
        (3, 6, (0, 0, 0)),
        (6, 9, (18, 200, 245)),
    ):
        for u, v in np.rint(grid[i, :, start:stop]).reshape(-1, 2).astype(int):
            cv.circle(image, (int(u), int(v)), 2, color, -1)
    found: Fix | None = panels.locate(image)
    assert found is not None and abs(found.s - panels.steps[i]) < 45
    panels.register_hallway(camera.copy())
    assert panels.grid[0] is grid


def test_effective_epoch_and_independent_evidence_across_seam() -> None:
    rail: Track = track()
    t: int = 1_797_667_379_750_763_495
    for v in (0, -495.46, 100, 236.79, 250, 495.46):
        for i, j in ((0, 0), (-100, 0), (-100, -100), (100, 100), (-65, 35)):
            gate: Consensus = Consensus(rail)
            gate.update("station", t + i * 10**6, Fix(v * i / 1000 % rail.length, 2))
            gate.update("hallway", t + j * 10**6, Fix(v * j / 1000 % rail.length, 13))
            gate.update("falcon", t, None)
            fix = gate.match(t, t + 150_000_000)
            assert fix and abs(rail.delta(fix.s, v * (gate.epoch - t) * 1e-9)) < 1e-6
            assert fix.speed_sigma < 0
            assert gate.match(t + 1, t + 150_000_000) is None
    gate = Consensus(rail)
    gate.update("station", t, Fix(0, 2))
    gate.update("hallway", t, Fix(0, 13))
    assert gate.match(t, t)
    gate.update("hallway", t + 66_650_000, Fix(33, 13))
    fix = gate.match(t + 66_650_000, t + 66_650_000)
    assert fix and fix.s == 33 and fix.sigma == 13 and gate.epoch == t + 66_650_000


def test_signed_rear_grid_on_both_sides_of_closure() -> None:
    from unittest.mock import patch

    rail: Track = track()
    detector: Panels = Panels(rail, rig())
    camera: np.ndarray = np.eye(4)
    camera[:3, 3] = [500, 0, 1000]
    view: View = View(camera, np.array([[500, 0, 960], [0, 500, 540], [0, 0, 1.0]]))
    image: np.ndarray = np.zeros((1080, 1920, 3), np.uint8)
    for t in (-24, 24):

        def score(red: np.ndarray, uv: np.ndarray) -> np.ndarray:
            expected: np.ndarray = view.project(
                rail.poses(np.array([t])), detector.rig.end_xyz
            )
            return (np.max(abs(uv - expected), axis=(1, 2)) < 0.001).astype(float)

        with patch.object(detector.rig, "end_score", side_effect=score):
            found = detector.confirm(image, view, Fix(t % rail.length, 2))
            assert found is not None and abs(rail.delta(found[0].s, t)) < 1e-7


def test_evidence_sidecar(tmp_path: Path) -> None:
    import json

    from oasis_perception.train.evidence import Sidecar
    from oasis_perception.train.evidence import Trace

    path: Path = tmp_path / "trace.jsonl"
    out: Sidecar = Sidecar(path)
    gate: Consensus = Consensus(track())
    t: int = 1_797_667_379_750_763_495
    gate.update("station", t, Fix(100, 2))
    gate.update("hallway", t + 2, Fix(101, 13, 20, 2))
    trace: Trace = {}
    result = gate.match(t, t + 2, trace)
    out.emit("attempt", "station", t, fusion=trace, result=result)
    out.close()
    row = json.loads(path.read_text())
    assert not out.lost and not out.error and row["ns"] == t
    assert row["fusion"]["weights"][1]["velocity"] == 1.0
    assert row["fusion"]["weights"][1]["position"] < 0.03
    other: Sidecar = Sidecar(path)
    other.close()
    assert other.error and json.loads(path.read_text()) == row


def test_correlated_measurements_and_reuse() -> None:
    gate: Consensus = Consensus(track(), conservative=True)
    t: int = 1700000000000000000
    for name in ("station", "hallway", "falcon"):
        gate.update(name, t, Fix(40, 6, 130, 45) if name == "falcon" else Fix(40, 6))
    trace: dict = {}
    a = gate.match(t, t, trace)
    assert a and a.cameras == 7 and a.sigma == 6 and a.speed_sigma == 45
    assert trace["position_mask"] == 7 and trace["velocity_mask"] == 4
    gate.update("hallway", t + 60000000, Fix(49, 6))
    b = gate.match(t + 60000000, t + 60000000, trace)
    assert b and b.cameras == 2 and b.speed_sigma < 0
    assert gate.match(t + 60000000, t + 60000000) is None


def test_hallway_jump_and_falcon_reacquisition() -> None:
    from unittest.mock import patch

    from oasis_perception.train.diagnostic import Bridge
    from oasis_perception.train.diagnostic import Continuity

    rail: Track = track()
    hall: Continuity = Continuity(rail)
    t: int = 1700000000000000000
    assert hall.accept(t, Fix(98, 32))
    assert not hall.accept(t + 334000000, Fix(4752, 32))
    assert not hall.accept(t + 599000000, Fix(4746, 32))
    assert hall.accept(t + 866000000, Fix(354, 32))
    bridge: Bridge = Bridge(Panels(rail, rig()))
    image: np.ndarray = np.zeros((1080, 1920, 3), np.uint8)
    camera: np.ndarray = np.eye(4)
    camera[:3, 3] = [0, 0, 1800]
    view: View = View(camera, np.array([[600, 0, 960], [0, 600, 540], [0, 0, 1.0]]))
    assert bridge.update(t, image, view, {}) is None

    def score(red: np.ndarray, uv: np.ndarray) -> np.ndarray:
        target: np.ndarray = view.project(
            rail.poses(np.array([x])), bridge.panels.rig.end_xyz
        )
        return (np.max(abs(uv - target - [-2, 0]), axis=(1, 2)) < 0.001).astype(float)

    with patch.object(bridge.panels.rig, "end_score", side_effect=score):
        for x, dt in ((356, 0), (428, 170), (536, 380), (600, 1500)):
            ns: int = t + dt * 1000000
            assert bridge.update(ns - 1, image, None, {}) is None
            f = bridge.update(ns, image, view, {})
            assert f and abs(f.s - x) < 0.01 and f.speed_sigma < 0
            assert bridge.update(ns, image, view, {}) is None


def test_conflicting_singles_are_ranked_by_precision() -> None:
    t: int = 1797811822291260384
    for first in ("station", "desk"):
        gate = Consensus(track())
        for name in (first, "desk" if first == "station" else "station"):
            gate.update(name, t, Fix(150, 12) if name == "station" else Fix(3109, 6))
        assert gate.match(t, t) == Fix(3109, 6, cameras=16)
        assert gate.match(t, t) is None
