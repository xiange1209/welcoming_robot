"""示範模式：模型自己呼叫 navigate_tool 時，結果文字不能讓它說成「權限不足」。★ 2026-11-30"""

import types

import pytest

from smartnav_llm import llm_service_node as mod

Result = mod.RequestNavigation.Result


def text(message, outcome=Result.OUTCOME_DENIED):
    n = object.__new__(mod.LLMServiceNode)
    n._nav_local = types.SimpleNamespace(last=None)
    wrapped = types.SimpleNamespace(status=6, result=types.SimpleNamespace(outcome=outcome, success=False, message=message))
    return n._nav_result_text(wrapped)


def test_no_drive_is_not_called_a_permission_problem():
    ap = pytest.importorskip("smartnav_brain.access_policy")
    out = text(ap.NO_DRIVE_REPLY)
    assert "權限不足" not in out and "不可重試" in out and ap.NO_DRIVE_REPLY in out


def test_ordinary_refusal_is_unchanged():
    out = text("貴賓室是貴賓專屬的區域，需要的話請洽櫃檯行員協助。")
    assert out == "執行結果: 失敗（不可重試）, 詳細信息: 權限不足。請對客人說：貴賓室是貴賓專屬的區域，需要的話請洽櫃檯行員協助。"
