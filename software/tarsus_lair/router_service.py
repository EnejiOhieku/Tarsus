"""The Zenoh router on a phone, as an Android foreground service."""
import json, os, threading
from android_parts import allow_multicast
from rosz import own_router

allow_multicast()
partner, join = json.loads(os.environ.get('PYTHON_SERVICE_ARGUMENT') or '["", true]')
link = own_router(partner, join)
threading.Event().wait()
