"""Batch experiments: experiment specs -> resolved scenarios -> headless Unreal runs -> manifest -> summary."""

from .analysis import METRICS, markdown_table, report, summarize
from .spec import Experiment, ExperimentError, Run, expand, load_experiment, parse_experiment

__all__ = [
    "METRICS",
    "Experiment",
    "ExperimentError",
    "Run",
    "expand",
    "load_experiment",
    "markdown_table",
    "parse_experiment",
    "report",
    "summarize",
]
