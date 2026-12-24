"""The Zenoh router on a phone, as an Android foreground service."""
import threading
from android_parts import allow_multicast
from rosz import ZenohLink

allow_multicast()
link = ZenohLink()
threading.Event().wait()
