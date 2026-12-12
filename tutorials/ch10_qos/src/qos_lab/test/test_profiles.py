import pytest
from qos_lab.profiles import compatible, make_qos


@pytest.mark.parametrize('pub, sub, ok, policy', [
    (('reliable', 'volatile'), ('reliable', 'volatile'), True, ''),
    (('reliable', 'volatile'), ('best_effort', 'volatile'), True, ''),
    (('best_effort', 'volatile'), ('reliable', 'volatile'), False, 'RELIABILITY'),
    (('reliable', 'transient_local'), ('reliable', 'volatile'), True, ''),
    (('reliable', 'volatile'), ('reliable', 'transient_local'), False, 'DURABILITY'),
])
def test_compatible(pub, sub, ok, policy):
    assert compatible(make_qos(*pub), make_qos(*sub)) == (ok, policy)


def test_unknown_value():
    with pytest.raises(ValueError):
        make_qos('sometimes')
