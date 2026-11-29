"""Bounded shutdown for observation-only nodes, including repeated signals.

Signal handlers only set a flag. ROS message conversion and JSONL drain finish
with a live context; no KeyboardInterrupt is injected into C message conversion.
"""
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions


def run_observer(factory):
    stopped=False
    def stop(signum,frame):
        nonlocal stopped
        stopped=True
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    node=factory()
    try:
        while not stopped and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
    finally:
        close=getattr(node,'close',None)
        if close:close()
        node.destroy_node();rclpy.try_shutdown()
