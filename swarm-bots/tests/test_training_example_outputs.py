from pathlib import Path
import inspect
from unittest.mock import Mock

import pytest

from examples.train_policy import create_run_directory, make_parser, run_experiment
from swarmbots.learn import make_training, train


def test_python_and_example_share_the_default_architecture() -> None:
    example_variant = make_parser().parse_args([]).variant
    assert example_variant == "mappo__deepset_critic"
    for function in (make_training, train):
        assert inspect.signature(function).parameters["variant"].default == example_variant


@pytest.mark.parametrize("scale", ["5M-2L", "5M-3L", "custom"])
def test_fresh_runs_keep_scale_seed_and_repetitions_separate(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, scale: str,
) -> None:
    monkeypatch.chdir(tmp_path)
    args = make_parser().parse_args(["--variant", "tmasac", "--model-scale", scale, "--seed", "7", "--no-nop"])
    first = create_run_directory(args)
    second = create_run_directory(args)
    assert first != second
    assert first.is_dir() and second.is_dir()
    assert first.parent == Path("runs/SwarmBots-WallEasy-v0/tmasac") / scale / "seed-7"
    assert first.name.startswith("no-nop-")


def test_explicit_run_directory_cannot_overwrite_an_existing_run(tmp_path: Path) -> None:
    args = make_parser().parse_args(["--run-dir", str(tmp_path / "experiment")])
    run_dir = create_run_directory(args)
    result = run_dir / "evaluation.json"
    result.write_text("saved result", encoding="utf-8")
    with pytest.raises(FileExistsError):
        run_experiment(args)
    assert result.read_text(encoding="utf-8") == "saved result"


def test_example_forwards_whole_update_collection_and_default_budget(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    args = make_parser().parse_args([
        "--variant", "tmasac", "--num-envs", "64", "--rollout-steps-per-env", "2",
        "--run-dir", str(tmp_path / "run"),
    ])
    train = Mock(side_effect=RuntimeError("stop after training arguments"))
    monkeypatch.setattr("examples.train_policy.train", train)
    with pytest.raises(RuntimeError, match="stop after training arguments"):
        run_experiment(args)
    assert train.call_args.kwargs["num_envs"] == 64
    assert train.call_args.kwargs["rollout_steps_per_env"] == 2
    assert train.call_args.kwargs["total_timesteps"] == 10_000_000


@pytest.mark.parametrize("benchmark_id", ("SwarmBots-WallEasy-v0", "SwarmBots-POWallMedium-v0"))
def test_custom_robot_settings_are_shared_across_example_stages(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, benchmark_id: str,
) -> None:
    config = Path(__file__).resolve().parents[1] / "configs" / "robots" / "tetrahedral_wall.toml"
    args = make_parser().parse_args([
        benchmark_id, "--robot-config", str(config), "--robot-set", "scenario.swarm_start_y=0.0",
        "--run-dir", str(tmp_path / "run"),
    ])
    train_mock = Mock()
    evaluate_mock = Mock()
    evaluate_mock.return_value.mean_return = 1.0
    evaluate_mock.return_value.to_dict.return_value = {}
    record_mock = Mock()
    monkeypatch.setattr("examples.train_policy.train", train_mock)
    monkeypatch.setattr("examples.train_policy.as_benchmark_policy", Mock())
    monkeypatch.setattr("examples.train_policy.evaluate_policy", evaluate_mock)
    monkeypatch.setattr("examples.train_policy.record_policy", record_mock)
    run_experiment(args)

    options = train_mock.call_args.kwargs
    scenario_kwargs = options["scenario_kwargs"]
    assert scenario_kwargs["swarm"].robot.mass_kg == pytest.approx(0.7)
    assert 2 * scenario_kwargs["swarm"].max_unit_extent <= 0.20
    assert scenario_kwargs["swarm_start_y"] == 0.0
    assert scenario_kwargs["require_cooperative_crossing"]
    assert scenario_kwargs["swarm"].num_units == 2
    assert scenario_kwargs["actuator_strength"] == 0.2575
    if benchmark_id == "SwarmBots-WallEasy-v0":
        assert scenario_kwargs["wall_height"] == pytest.approx(0.21115)
        assert scenario_kwargs["wall_distance"] == pytest.approx(0.12875)
    else:
        assert scenario_kwargs["wall_height"] == pytest.approx(0.23175)
        assert scenario_kwargs["wall_distance"].low == pytest.approx(0.1236)
        assert scenario_kwargs["wall_distance"].high == pytest.approx(0.1854)
    assert options["rollout_steps_per_env"] == 16
    assert options["algorithm_kwargs"]["learning_rate"] == 0.0003
    assert options["use_nop"] is False
    for stage in (evaluate_mock, record_mock):
        assert stage.call_args.kwargs["episode_length"] == options["episode_length"] == 800
        assert stage.call_args.kwargs["env_kwargs"] is options["env_kwargs"]
        assert stage.call_args.kwargs["scenario_kwargs"] is scenario_kwargs
