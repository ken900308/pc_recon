import json
import math
import os
import time
from pathlib import Path

import torch

from mast3r_slam.config import config

try:
    import fcntl
except ImportError:  # pragma: no cover - Linux-only in the target runtime
    fcntl = None


def _feature_log_config():
    debug_cfg = config.get("debug", {})
    if not isinstance(debug_cfg, dict):
        return {}
    log_cfg = debug_cfg.get("feature_log", {})
    return log_cfg if isinstance(log_cfg, dict) else {}


def feature_logging_enabled(section=None):
    log_cfg = _feature_log_config()
    if not log_cfg.get("enabled", False):
        return False
    if section is None:
        return True
    return log_cfg.get(section, True)


def get_preview_limit():
    return int(_feature_log_config().get("preview_limit", 20))


def _log_path():
    path = _feature_log_config().get("path", "logs/retrieval_debug/log.txt")
    return Path(path)


def _scalar(value):
    if isinstance(value, torch.Tensor):
        value = value.detach().cpu().item()
    if hasattr(value, "item"):
        value = value.item()
    if isinstance(value, bool):
        return value
    if isinstance(value, int):
        return int(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            return None
        return float(value)
    return value


def _stats_from_tensor(values):
    if values.numel() == 0:
        return None
    values = values.reshape(-1).float()
    values = values[torch.isfinite(values)]
    if values.numel() == 0:
        return None
    return {
        "mean": _scalar(values.mean()),
        "std": _scalar(values.std(unbiased=False)),
        "min": _scalar(values.min()),
        "max": _scalar(values.max()),
    }


def tensor_summary(tensor, include_norm=True):
    if tensor is None:
        return None

    with torch.no_grad():
        t = tensor.detach()
        summary = {
            "shape": list(t.shape),
            "dtype": str(t.dtype),
            "device": str(t.device),
            "numel": int(t.numel()),
        }
        if t.numel() == 0:
            return summary

        if t.is_floating_point():
            finite = torch.isfinite(t)
            finite_count = int(finite.sum().detach().cpu().item())
            summary["finite_count"] = finite_count
            summary["nan_count"] = int(torch.isnan(t).sum().detach().cpu().item())
            summary["inf_count"] = int(torch.isinf(t).sum().detach().cpu().item())
            summary["zero_frac"] = _scalar((t == 0).float().mean())
            values = t[finite]
        else:
            summary["finite_count"] = int(t.numel())
            values = t.reshape(-1)

        value_stats = _stats_from_tensor(values)
        if value_stats is not None:
            summary.update(value_stats)

        if include_norm and t.is_floating_point() and t.ndim > 0:
            norms = torch.linalg.vector_norm(t.float(), dim=-1)
            norm_stats = _stats_from_tensor(norms.reshape(-1))
            if norm_stats is not None:
                summary["last_dim_norm"] = norm_stats

        return summary


def tensor_preview(tensor, limit=None):
    if tensor is None:
        return None
    if limit is None:
        limit = get_preview_limit()
    with torch.no_grad():
        values = tensor.detach().reshape(-1)[:limit].cpu().tolist()
    return [_scalar(v) for v in values]


def _json_safe(value):
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    if isinstance(value, torch.Tensor):
        if value.numel() == 1:
            return _scalar(value)
        return tensor_preview(value)
    if hasattr(value, "item"):
        return _scalar(value)
    if isinstance(value, float):
        return _scalar(value)
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    return str(value)


def log_event(event, payload=None, section=None):
    if not feature_logging_enabled(section):
        return

    record = {
        "event": event,
        "pid": os.getpid(),
        "time": time.time(),
    }
    if payload:
        record.update(payload)

    path = _log_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    line = json.dumps(_json_safe(record), allow_nan=False, sort_keys=True) + "\n"

    with path.open("a", encoding="utf-8") as f:
        if fcntl is not None:
            fcntl.flock(f.fileno(), fcntl.LOCK_EX)
        try:
            f.write(line)
            f.flush()
        finally:
            if fcntl is not None:
                fcntl.flock(f.fileno(), fcntl.LOCK_UN)
