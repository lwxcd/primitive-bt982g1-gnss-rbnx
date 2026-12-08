# SPDX-License-Identifier: MulanPSL-2.0
"""Robonix primitive bridge for the Unicore BT-982G1 GNSS/RTK receiver."""
from __future__ import annotations

import json
import logging
import math
import os
from pathlib import Path
import threading
import time

from robonix_api import Err, Ok, Primitive
from .config import parse_config, resolve_port
from .ntrip import NtripClient, NtripStatus, config_from_env, load_env
from .receiver import Receiver
from .status import build_gnss_status, build_status, position_covariance

log = logging.getLogger(__name__)

gnss = Primitive(id=os.environ.get("RBNX_INSTANCE_NAME", "bt982g1_gnss"),
                 namespace="robonix/primitive/gnss")
config = parse_config({})
declared_topics = None
active = None


class _Active:
    def __init__(self, context, executor, node, receiver, ntrip_client,
                 ntrip_status, status_stop, status_thread):
        self.context = context
        self.executor = executor
        self.node = node
        self.receiver = receiver
        self.ntrip_client = ntrip_client
        self.ntrip_status = ntrip_status
        self.status_stop = status_stop
        self.status_thread = status_thread

    def stop(self):
        _teardown(self.receiver, self.ntrip_client, self.status_stop,
                  self.status_thread, self.executor, self.node, self.context)


def _teardown(receiver, ntrip_client, status_stop, status_thread, executor, node, context):
    if status_stop is not None:
        status_stop.set()
    if ntrip_client is not None:
        ntrip_client.join(timeout=3.0)
    if receiver is not None:
        receiver.stop()
        receiver.join(timeout=3.0)
    if status_thread is not None:
        status_thread.join(timeout=3.0)
    if executor is not None:
        try:
            executor.shutdown(timeout_sec=2.0)
        except Exception:  # noqa: BLE001
            pass
    if node is not None:
        node.destroy_node()
    if context is not None and context.ok():
        context.shutdown()


@gnss.on_init
def init(cfg):
    global config
    if active is not None:
        return Err("Deactivate before changing BT-982G1 configuration")
    try:
        parsed = parse_config(cfg)
    except ValueError as exc:
        return Err(str(exc))
    if declared_topics is not None and parsed["topics"] != declared_topics:
        return Err("Restart the provider to change already declared topic endpoints")
    config = parsed
    return Ok()


@gnss.on_activate
def activate():
    global active, declared_topics
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import TwistStamped
    from gnss.msg import GnssStatus
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import String

    try:
        port = resolve_port(config["serial"])
    except ValueError as exc:
        return Err(str(exc))
    frame_id = config["frame_id"]
    context = Context()
    executor = node = receiver = ntrip_client = status_thread = None
    status_stop = threading.Event()
    ntrip_status = NtripStatus(enabled=False)
    seen = set()
    ready = False

    def publish_fix(info, stamp=None):
        try:
            message = NavSatFix()
            message.header.stamp = (node.get_clock().now().to_msg()
                                    if stamp is None else stamp)
            message.header.frame_id = frame_id
            message.status.service = NavSatStatus.SERVICE_GPS
            quality = info.get("quality")
            lat, lon = info.get("lat"), info.get("lon")
            valid = (isinstance(lat, (int, float)) and isinstance(lon, (int, float))
                     and math.isfinite(lat) and math.isfinite(lon)
                     and quality is not None and quality > 0)
            covariance = None
            if valid:
                message.status.status = (NavSatStatus.STATUS_GBAS_FIX
                                         if quality in (2, 4, 5)
                                         else NavSatStatus.STATUS_FIX)
                message.latitude = float(lat)
                message.longitude = float(lon)
                # NavSatFix requires ellipsoid altitude; GGA reports MSL plus
                # geoid separation. Missing geoid separation publishes NaN.
                altitude = info.get("alt_ellipsoid")
                message.altitude = float(altitude) if altitude is not None else math.nan
                covariance = position_covariance(
                    receiver.sigma_for(info.get("utc_time")) if receiver is not None else None)
            else:
                message.status.status = NavSatStatus.STATUS_NO_FIX
                message.latitude = math.nan
                message.longitude = math.nan
                message.altitude = math.nan
            message.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            if covariance is not None:
                message.position_covariance[0] = covariance[0]
                message.position_covariance[4] = covariance[1]
                message.position_covariance[8] = covariance[2]
                message.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            fix_publisher.publish(message)
            if receiver is not None:
                receiver.record_fix_stamp(
                    message.header.stamp, valid=valid,
                    epoch_ms=info.get("solution_epoch_ms"),
                    utc_time=info.get("utc_time"))
        except Exception as exc:  # noqa: BLE001
            log.warning("fix publish failed: %s", exc)

    def publish_velocity(info):
        try:
            message = TwistStamped()
            message.header.stamp = node.get_clock().now().to_msg()
            message.header.frame_id = "gnss_enu"
            message.twist.linear.x = float(info["east_mps"])
            message.twist.linear.y = float(info["north_mps"])
            velocity_publisher.publish(message)
            if receiver is not None:
                receiver.record_velocity_stamp(message.header.stamp)
        except Exception as exc:  # noqa: BLE001
            log.warning("velocity publish failed: %s", exc)

    def on_fix_sample(message):
        if math.isfinite(message.latitude) and math.isfinite(message.longitude) \
                and message.status.status >= 0:
            seen.add("fix")

    def on_velocity_sample(message):
        if message.header.frame_id == "gnss_enu" and all(
                math.isfinite(value) for value in
                (message.twist.linear.x, message.twist.linear.y)):
            seen.add("velocity")

    def on_sigma(_info):
        # Late GST republishes the same fix stamp with covariance; it is not a new fix.
        if receiver is None:
            return
        info, stamp = receiver.latest_fix()
        if info is None or stamp is None:
            return
        if receiver.sigma_for(info.get("utc_time")) is None:
            return
        from builtin_interfaces.msg import Time
        header_stamp = Time()
        header_stamp.sec, header_stamp.nanosec = stamp
        publish_fix(info, header_stamp)

    def on_status_sample(message):
        if message.link_state != GnssStatus.LINK_UP:
            return
        # Without a required fix (indoor boot), a live serial link is enough:
        # the receiver keeps reporting status but has no measurement to time.
        if math.isfinite(message.measurement_age_s) or not config["require_fix"]:
            seen.add("status")

    def publish_status():
        snapshot = receiver.snapshot()
        ntrip_snapshot = ntrip_status.snapshot()
        fields = build_gnss_status(snapshot, ntrip_snapshot, frame_id)
        message = GnssStatus()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = frame_id
        message.state = fields["state"]
        message.receiver_quality = fields["receiver_quality"]
        message.fix_age_s = fields["fix_age_s"]
        message.measurement_age_s = fields["measurement_age_s"]
        message.satellites = fields["satellites"]
        message.hdop = fields["hdop"]
        message.differential_age_s = fields["differential_age_s"]
        message.utc_time = fields["utc_time"]
        fix_stamp = fields["fix_stamp"]
        if fix_stamp is not None:
            message.fix_stamp.sec, message.fix_stamp.nanosec = fix_stamp
            message.fix_stamp_valid = True
        message.position_covariance_source = fields["position_covariance_source"]
        message.link_state = fields["link_state"]
        message.link_error = fields["link_error"]
        message.correction_state = fields["correction_state"]
        message.correction_age_s = fields["correction_age_s"]
        message.corrections_fresh = fields["corrections_fresh"]
        message.velocity_age_s = fields["velocity_age_s"]
        # Sample association added by gnss/msg/GnssStatus (outdoor-field-ready).
        # Guarded so the package still runs against the earlier message.
        if hasattr(message, "velocity_stamp"):
            velocity_stamp = fields["velocity_stamp"]
            if velocity_stamp is not None:
                message.velocity_stamp.sec, message.velocity_stamp.nanosec = velocity_stamp
            message.velocity_stamp_valid = fields["velocity_stamp_valid"]
            message.velocity_matches_fix = fields["velocity_matches_fix"]
            message.speed_accuracy_mps = fields["speed_accuracy_mps"]
            if fields["solution_epoch_valid"]:
                message.solution_epoch_ms = fields["solution_epoch_ms"]
                message.solution_epoch_valid = True
        status_publisher.publish(message)
        if legacy_publisher is not None:
            legacy = String()
            legacy.data = json.dumps(build_status(snapshot, ntrip_snapshot, frame_id),
                                     ensure_ascii=False, allow_nan=False,
                                     separators=(",", ":"))
            legacy_publisher.publish(legacy)

    def status_loop():
        interval = 1.0 / config["status_rate_hz"]
        next_time = time.monotonic()
        while not status_stop.is_set():
            try:
                publish_status()
            except Exception as exc:  # noqa: BLE001
                log.warning("status publish failed: %s", exc)
            next_time += interval
            status_stop.wait(max(0.0, next_time - time.monotonic()))

    try:
        rclpy.init(context=context)
        executor = SingleThreadedExecutor(context=context)
        node = rclpy.create_node("bt982g1_gnss", context=context)
        executor.add_node(node)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        fix_publisher = node.create_publisher(NavSatFix, config["topics"]["fix"], qos)
        status_publisher = node.create_publisher(
            GnssStatus, config["topics"]["rtk_status"], qos)
        velocity_publisher = node.create_publisher(
            TwistStamped, config["topics"]["velocity"], qos)
        legacy_publisher = None
        if config["legacy_status_topic"]:
            legacy_publisher = node.create_publisher(
                String, config["legacy_status_topic"], qos)
        node.create_subscription(NavSatFix, config["topics"]["fix"], on_fix_sample, qos)
        node.create_subscription(GnssStatus, config["topics"]["rtk_status"],
                                 on_status_sample, qos)
        node.create_subscription(TwistStamped, config["topics"]["velocity"],
                                 on_velocity_sample, qos)

        receiver = Receiver(port, config["serial"]["baud"], config["serial"]["init_commands"],
                            publish_fix, log.info,
                            on_velocity=publish_velocity, on_sigma=on_sigma,
                            velocity_source=config["velocity_source"])
        receiver.start()
        ntrip = config["ntrip"]
        if ntrip["enabled"]:
            env_file = Path(ntrip["env_file"]).expanduser()
            ntrip_cfg = config_from_env(load_env(env_file))
            if ntrip_cfg is None:
                log.warning("NTRIP enabled but credentials are incomplete in %s; "
                            "running without corrections", env_file)
            else:
                ntrip_status = NtripStatus(
                    enabled=True,
                    correction_timeout_s=ntrip["correction_timeout_s"])
                ntrip_client = NtripClient(ntrip_cfg, ntrip_status, status_stop,
                                           receiver.fresh_gga, receiver.write, log.info,
                                           ntrip["reconnect_s"], ntrip["gga_interval_s"])
                ntrip_client.start()
                log.info("ntrip enabled: %s:%s mount=%s", ntrip_cfg.host,
                         ntrip_cfg.port, ntrip_cfg.mount)
        status_thread = threading.Thread(target=status_loop, daemon=True, name="status-publisher")
        status_thread.start()

        # Only samples received after the serial link and status loop start count.
        seen.clear()
        required = {"status"} if not config["require_fix"] else {"fix", "status"}
        if config["require_velocity"]:
            required.add("velocity")
        deadline = time.monotonic() + config["sentinel_timeout_s"]
        while not required.issubset(seen) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
        if not required.issubset(seen):
            missing = ", ".join(sorted(required - seen))
            return Err(f"No fresh BT-982G1 GNSS samples ({missing}); check the serial port, "
                       "receiver output, antenna sky view and NTRIP settings")
        for key, topic in config["topics"].items():
            if declared_topics is None:
                gnss.declare_ros2_topic(f"robonix/primitive/gnss/{key}", topic, qos="best_effort")
        declared_topics = dict(config["topics"])
        active = _Active(context, executor, node, receiver, ntrip_client,
                         ntrip_status, status_stop, status_thread)
        ready = True
        return Ok()
    except (ValueError, OSError) as exc:
        return Err(str(exc))
    finally:
        if not ready:
            _teardown(receiver, ntrip_client, status_stop, status_thread,
                      executor, node, context)


@gnss.on_deactivate
def deactivate():
    global active
    if active is not None:
        active.stop()
        active = None
    return Ok()


@gnss.on_shutdown
def shutdown():
    global active
    if active is not None:
        active.stop()
        active = None
    return Ok()


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    gnss.run()
