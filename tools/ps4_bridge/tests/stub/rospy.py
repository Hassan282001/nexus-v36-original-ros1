import time, threading
PUBS=[]; SUBS={}; LOCK=threading.Lock()
def init_node(*a, **k): pass
def is_shutdown(): return False
class Publisher:
    def __init__(self, topic, typ, queue_size=1, latch=False): self.topic=topic
    def publish(self, msg):
        with LOCK: PUBS.append((time.monotonic(), self.topic, msg))
        if self.topic=="/nexus/frame_absolute/command":
            import lift_sim; lift_sim.target=msg.data
class Subscriber:
    def __init__(self, topic, typ, cb): SUBS[topic]=cb
class Rate:
    def __init__(self, hz): self.p=1.0/hz
    def sleep(self): time.sleep(self.p)
