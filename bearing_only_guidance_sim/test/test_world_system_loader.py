"""A visible system service alone must not trigger loading into entity zero."""
import sys
from pathlib import Path
import pytest
from gz.msgs.world_stats_pb2 import WorldStatistics
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_pb2 import Entity
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import load_world_system as loader


def test_wait_for_initialized_world_even_when_service_is_already_visible(monkeypatch):
    callbacks = []
    sent = []
    stats = [WorldStatistics(iterations=0), WorldStatistics(iterations=1)]
    delivered = []

    class Node:
        def unsubscribe(self, topic): return True
        def subscribe(self, kind, topic, callback):
            assert kind is WorldStatistics and topic == '/world/baylands/stats'
            callbacks.append(callback)
            return True
        def service_list(self): return ['/world/baylands/entity/system/add']
        def request(self, service, msg, *args):
            assert len(delivered) == 2  # Iteration zero must not authorize loading.
            assert msg.entity.type == Entity.WORLD and msg.entity.id == 0
            sent.append(msg)
            return True, Boolean(data=True)

    def deliver(_):
        event = stats.pop(0)
        delivered.append(event)
        callbacks[0](event)
    monkeypatch.setattr(loader, 'Node', Node)
    monkeypatch.setattr(loader.time, 'sleep', deliver)
    config = Path(__file__).resolve().parents[1] / 'config/targets.yaml'
    monkeypatch.setattr(sys, 'argv', ['load_world_system.py', 'baylands', str(config)])
    loader.main()
    assert len(sent) == 1


def test_uninitialized_world_times_out_without_submitting_plugin(monkeypatch):
    class Node:
        def unsubscribe(self, topic): return True
        def subscribe(self, *args): return True
        def service_list(self): return ['/world/baylands/entity/system/add']
        def request(self, *args): pytest.fail('World has not initialized')
    monkeypatch.setattr(loader, 'Node', Node)
    times = iter((0., 2.))
    monkeypatch.setattr(loader.time, 'monotonic', lambda: next(times))
    config = Path(__file__).resolve().parents[1] / 'config/targets.yaml'
    monkeypatch.setattr(sys, 'argv', ['load_world_system.py', 'baylands', str(config), '--world-timeout', '1'])
    with pytest.raises(RuntimeError, match='World initialization/statistics'):
        loader.main()


@pytest.mark.parametrize('sent,data,error', [(False, False, 'timed out'), (True, False, 'rejected')])
def test_attachment_failure_is_single_request(monkeypatch, sent, data, error):
    calls = []
    class Node:
        def subscribe(self, kind, topic, callback):
            callback(WorldStatistics(iterations=1))
            return True
        def service_list(self): return ['/world/test/entity/system/add']
        def request(self, *args):
            calls.append(args)
            assert args[-1] == 30000
            return sent, Boolean(data=data)
    monkeypatch.setattr(loader, 'Node', Node)
    config = Path(__file__).resolve().parents[1] / 'config/targets.yaml'
    monkeypatch.setattr(sys, 'argv', ['load_world_system.py', 'test', str(config)])
    with pytest.raises(RuntimeError, match=error): loader.main()
    assert len(calls) == 1


def test_plugin_xml_release_gate_is_explicit():
    from target_config import load_target_config
    config = load_target_config(Path(__file__).resolve().parents[1] / 'config/targets.yaml')
    config['motion']['mode'] = 'straight'
    default = loader.plugin_xml(config)
    enabled = loader.plugin_xml(config, release_gate=True)
    assert '<release_gate>false</release_gate>' in default
    assert '<release_gate>true</release_gate>' in enabled
    assert '<mode>straight</mode>' in default
