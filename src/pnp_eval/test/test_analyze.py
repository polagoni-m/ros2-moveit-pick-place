"""Annotations relabel a scene as an infrastructure fault without dropping it."""
from pnp_eval.analyze import apply_annotations


def scenes():
    return [{'seed': 28, 'stack_fault': False}, {'seed': 29, 'stack_fault': False}]


ANN = [{'condition': 'perception', 'seed': 29, 'stack_fault': True,
        'fault_reason': 'bridge crashed', 'evidence': 'x.txt'}]


def test_annotation_marks_only_the_named_scene_and_keeps_all_scenes():
    s = scenes()
    used = apply_annotations(s, 'perception', ANN)
    assert len(s) == 2
    assert used == ANN
    assert s[1]['stack_fault'] and s[1]['fault_reason'] == 'bridge crashed'
    assert not s[0]['stack_fault']


def test_annotation_for_another_condition_is_ignored():
    s = scenes()
    assert apply_annotations(s, 'oracle', ANN) == []
    assert not any(x['stack_fault'] for x in s)


def test_scene_already_flagged_is_not_reannotated():
    s = scenes()
    s[1].update(stack_fault=True, fault_reason='run_task timed out')
    assert apply_annotations(s, 'perception', ANN) == []
    assert s[1]['fault_reason'] == 'run_task timed out'
