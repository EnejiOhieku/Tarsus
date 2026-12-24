"""Routers that find each other: a phone, a laptop, another phone."""
import time
from conftest import free_port, wait
from rosz import ZenohLink, own_router


def hears(a, b):
    got = []; a.subscribe('here/we/are', got.append); put = b.publisher('here/we/are')
    def heard(): put(b'hi', b'tag'); return got
    wait(heard, 5)


def test_whoever_comes_later_is_linked_and_may_leave():
    phone = own_router(port=free_port()); assert phone.linked() == []; time.sleep(4)
    for _ in range(2):
        port = free_port(); laptop = ZenohLink(listen=f'0.0.0.0:{port}'); wait(phone.linked); assert len(phone.linked()) == 1 and phone.linked() == phone.linked(); hears(phone, laptop); hears(laptop, phone)
        guest = ZenohLink(f'127.0.0.1:{port}'); assert len(guest.linked()) == 1; guest.close()        # a client sees what its router is linked to
        laptop.close(); wait(lambda: phone.linked() == [])
    phone.close()


def test_two_programs_on_one_computer():
    port = free_port(); first = ZenohLink(listen=f'0.0.0.0:{port}'); second = own_router(join=False, port=port); wait(second.linked); hears(first, second); second.close(); first.close()


def test_a_typed_address_is_tried_until_it_answers():
    at = f'127.0.0.1:{free_port()}'; phone = own_router(at, join=False, port=free_port()); time.sleep(2); laptop = ZenohLink(listen=at); wait(phone.linked); hears(phone, laptop); laptop.close(); phone.close()


def test_not_linked_unless_wanted():
    a, b = own_router(join=False, port=free_port()), ZenohLink(listen=f'0.0.0.0:{free_port()}'); time.sleep(3); assert a.linked() == []; a.close(); b.close()
