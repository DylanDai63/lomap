#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""
FSA Generator for VLFM-LTL Integration

This script generates a Finite State Automaton (FSA) from an LTL formula
and exports it to a YAML file that can be loaded by Python 3.9 projects.

Usage:
    python2.7 generate_fsa.py --formula "F(chair && F(bed && F toilet))" --output task_fsa.yaml

Requirements:
    - Python 2.7
    - lomap package
    - pyyaml
    - Spot (ltl2tgba) installed

Author: Generated for VLFM-LTL integration
"""

from __future__ import print_function
import sys
import os
import argparse
import yaml

# Add lomap to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from lomap import Fsa


def parse_guard_to_conditions(guard, props):
    """
    Parse a guard string into a simple condition format.

    Args:
        guard: Guard string like "((chair) && (!(bed)))"
        props: Dictionary of proposition names to bitmaps

    Returns:
        Dictionary with 'require' (must be true) and 'forbid' (must be false) lists
    """
    conditions = {
        'require': [],  # propositions that must be true
        'forbid': []    # propositions that must be false
    }

    if guard == '(1)':
        # Accept any input
        return conditions

    if guard == '(0)':
        # Never accept
        return None

    for prop in props:
        # Check if prop is required (positive)
        if '({})'.format(prop) in guard or '({}) '.format(prop) in guard:
            # Check if it's negated
            if '!({})'.format(prop) in guard or '(!{})'.format(prop) in guard or '(!({}))'.format(prop) in guard:
                conditions['forbid'].append(prop)
            else:
                conditions['require'].append(prop)

    return conditions


def bitmap_to_props(bitmap, props):
    """
    Convert bitmap to list of propositions that are true.

    Args:
        bitmap: Integer bitmap value
        props: Dictionary of proposition names to bitmap values

    Returns:
        Set of proposition names that are true for this bitmap
    """
    true_props = set()
    for prop, bit in props.items():
        if bitmap & bit:
            true_props.add(prop)
    return true_props


def fsa_to_dict(fsa):
    """
    Convert FSA to a dictionary suitable for YAML export.

    Args:
        fsa: lomap.Fsa object

    Returns:
        Dictionary representation of the FSA
    """
    # Get all states
    states = list(fsa.g.nodes())

    # Get initial state (should be single state for deterministic FSA)
    initial_state = list(fsa.init.keys())[0] if fsa.init else None

    # Get accepting/final states
    accepting_states = list(fsa.final)

    # Get propositions
    props = dict(fsa.props)
    prop_names = list(props.keys())

    # Build transitions in a clean format
    transitions = []
    for u, v, data in fsa.g.edges(data=True):
        guard = data.get('guard', data.get('label', ''))
        input_bitmaps = data.get('input', set())

        # Parse guard to simple conditions
        conditions = parse_guard_to_conditions(guard, props)

        # Also include which proposition combinations trigger this transition
        triggering_props = []
        for bitmap in input_bitmaps:
            true_props = bitmap_to_props(bitmap, props)
            triggering_props.append(sorted(list(true_props)))

        transition = {
            'from': u,
            'to': v,
            'guard': guard,
            'conditions': conditions,
            'triggering_inputs': triggering_props
        }
        transitions.append(transition)

    # Create the output dictionary
    fsa_dict = {
        'name': fsa.name,
        'formula': fsa.name.split('formula: ')[-1] if 'formula:' in fsa.name else '',
        'propositions': prop_names,
        'proposition_bits': props,
        'states': states,
        'initial_state': initial_state,
        'accepting_states': accepting_states,
        'transitions': transitions,
        'metadata': {
            'generator': 'lomap',
            'python_version': '2.7',
            'format_version': '1.0'
        }
    }

    return fsa_dict


def generate_simplified_fsa(fsa):
    """
    Generate a simplified FSA representation optimized for runtime use.

    This creates a lookup table that makes state transitions easy:
    Given current_state and found_target, what's the next state?

    Args:
        fsa: lomap.Fsa object

    Returns:
        Dictionary with simplified transition lookup
    """
    props = dict(fsa.props)
    prop_names = list(props.keys())
    initial_state = list(fsa.init.keys())[0] if fsa.init else None
    accepting_states = list(fsa.final)

    # Build a transition lookup: state -> {proposition_set -> next_state}
    # For each state, find what single proposition leads where
    transition_table = {}

    for state in fsa.g.nodes():
        transition_table[state] = {}

        for _, next_state, data in fsa.g.out_edges(state, data=True):
            input_bitmaps = data.get('input', set())

            for bitmap in input_bitmaps:
                true_props = bitmap_to_props(bitmap, props)
                # Use frozenset key converted to tuple for YAML serialization
                props_key = tuple(sorted(true_props)) if true_props else ('_none_',)

                # For each proposition combination, record the next state
                if props_key not in transition_table[state]:
                    transition_table[state][props_key] = next_state

    # Convert to list format for YAML
    transition_list = []
    for state, next_states in transition_table.items():
        for props_tuple, next_state in next_states.items():
            transition_list.append({
                'from': state,
                'to': next_state,
                'when_true': list(props_tuple) if props_tuple != ('_none_',) else []
            })

    simplified = {
        'propositions': prop_names,
        'initial_state': initial_state,
        'accepting_states': accepting_states,
        'states': list(fsa.g.nodes()),
        'transitions': transition_list
    }

    return simplified


def main():
    parser = argparse.ArgumentParser(
        description='Generate FSA from LTL formula and export to YAML'
    )
    parser.add_argument(
        '--formula', '-f',
        type=str,
        required=True,
        help='LTL formula (e.g., "F(chair && F(bed && F toilet))")'
    )
    parser.add_argument(
        '--output', '-o',
        type=str,
        default='task_fsa.yaml',
        help='Output YAML file path (default: task_fsa.yaml)'
    )
    parser.add_argument(
        '--simplified', '-s',
        action='store_true',
        help='Also generate simplified transition table'
    )
    parser.add_argument(
        '--verbose', '-v',
        action='store_true',
        help='Print verbose output'
    )

    args = parser.parse_args()

    if args.verbose:
        print("=" * 60)
        print("FSA Generator for VLFM-LTL Integration")
        print("=" * 60)
        print("Formula: {}".format(args.formula))
        print("Output:  {}".format(args.output))
        print("")

    # Create FSA from formula
    if args.verbose:
        print("Generating FSA from LTL formula...")

    fsa = Fsa()
    try:
        fsa.from_formula(args.formula)
    except Exception as e:
        print("Error generating FSA: {}".format(e))
        sys.exit(1)

    if args.verbose:
        print("FSA generated successfully!")
        print("  States: {}".format(len(fsa.g.nodes())))
        print("  Transitions: {}".format(len(fsa.g.edges())))
        print("  Initial: {}".format(list(fsa.init.keys())))
        print("  Accepting: {}".format(list(fsa.final)))
        print("  Propositions: {}".format(list(fsa.props.keys())))
        print("")

    # Convert to dictionary
    fsa_dict = fsa_to_dict(fsa)

    # Add simplified version if requested
    if args.simplified:
        fsa_dict['simplified'] = generate_simplified_fsa(fsa)

    # Write to YAML
    if args.verbose:
        print("Writing YAML to {}...".format(args.output))

    with open(args.output, 'w') as f:
        yaml.dump(fsa_dict, f, default_flow_style=False, allow_unicode=True)

    if args.verbose:
        print("Done!")
        print("")
        print("YAML file structure:")
        print("  - name: FSA name")
        print("  - formula: Original LTL formula")
        print("  - propositions: List of target names")
        print("  - states: List of state names")
        print("  - initial_state: Starting state")
        print("  - accepting_states: Goal states")
        print("  - transitions: List of state transitions")
        if args.simplified:
            print("  - simplified: Easy-to-use transition table")

    # Print summary
    print("\nFSA exported to: {}".format(args.output))
    print("States: {}, Transitions: {}, Propositions: {}".format(
        len(fsa_dict['states']),
        len(fsa_dict['transitions']),
        len(fsa_dict['propositions'])
    ))


if __name__ == '__main__':
    main()
