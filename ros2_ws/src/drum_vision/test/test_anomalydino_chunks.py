"""AnomalyDINO 의 k-NN 을 기준 방향으로 쪼개 계산해도 한 번에 곱한 것과 같은지 (torch 가 있는 파이썬에서만)."""
import pytest

torch = pytest.importorskip("torch")

from drum_vision.anomaly.anomalydino import nearest_similarity  # noqa: E402


def _unit(n, d, seed):
    g = torch.Generator().manual_seed(seed)
    return torch.nn.functional.normalize(torch.randn(n, d, generator=g), dim=1)


@pytest.mark.parametrize("k", [1, 3])
@pytest.mark.parametrize("chunk", [1, 7, 1000, 5000, 10**6])
def test_chunked_knn_matches_the_one_shot_product(k, chunk):
    queries, memory = _unit(64, 32, 0), _unit(5000, 32, 1)
    whole = (queries @ memory.T).topk(k, dim=1).values.mean(1)
    assert torch.allclose(nearest_similarity(queries, memory, k, bank_chunk=chunk), whole, atol=1e-6)


def test_k_larger_than_the_bank_and_a_short_last_chunk():
    queries, memory = _unit(5, 8, 2), _unit(3, 8, 3)
    whole = (queries @ memory.T).topk(3, dim=1).values.mean(1)
    assert torch.allclose(nearest_similarity(queries, memory, 10, bank_chunk=2), whole, atol=1e-6)
