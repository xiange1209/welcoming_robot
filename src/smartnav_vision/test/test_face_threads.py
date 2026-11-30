"""人臉模型的執行緒限制（★ 2026-11-30）：建 session 時真的帶到執行緒數、離開後還原、關得掉。"""

import pytest

model_zoo = pytest.importorskip("insightface.model_zoo.model_zoo")
from smartnav_vision import face_engine  # noqa: E402


@pytest.fixture
def captured(monkeypatch):
    calls = []

    class FakeSession:
        def __init__(self, model_path, **kwargs):
            calls.append((model_path, kwargs))

    monkeypatch.setattr(model_zoo, "PickableInferenceSession", FakeSession)
    return calls


def test_session_gets_one_thread_and_class_is_restored(captured):
    base = model_zoo.PickableInferenceSession
    with face_engine.limited_session_threads(1) as limited:
        assert limited is True
        model_zoo.PickableInferenceSession("a.onnx", providers=["CPUExecutionProvider"], provider_options=None)
    path, kwargs = captured[0]
    assert path == "a.onnx" and kwargs["providers"] == ["CPUExecutionProvider"]
    assert kwargs["sess_options"].intra_op_num_threads == 1
    assert kwargs["sess_options"].inter_op_num_threads == 1
    assert model_zoo.PickableInferenceSession is base


def test_zero_keeps_library_default(captured):
    with face_engine.limited_session_threads(0) as limited:
        assert limited is False
        model_zoo.PickableInferenceSession("a.onnx", providers=[])
    assert "sess_options" not in captured[0][1]


def test_explicit_options_are_kept(captured):
    marker = object()
    with face_engine.limited_session_threads(1):
        model_zoo.PickableInferenceSession("a.onnx", sess_options=marker)
    assert captured[0][1]["sess_options"] is marker


def test_restored_even_if_model_loading_fails(captured):
    base = model_zoo.PickableInferenceSession
    with pytest.raises(RuntimeError):
        with face_engine.limited_session_threads(1):
            raise RuntimeError("模型壞了")
    assert model_zoo.PickableInferenceSession is base


def test_other_insightface_version_without_the_class(monkeypatch):
    monkeypatch.delattr(model_zoo, "PickableInferenceSession")
    with face_engine.limited_session_threads(1) as limited:
        assert limited is False


def test_engine_default_is_one_thread():
    import inspect

    assert inspect.signature(face_engine.FaceEngine.__init__).parameters["ort_threads"].default == 1
