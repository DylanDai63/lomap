#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""
Example: Generate FSA for Navigation Task

This script generates FSA for VLFM-LTL integration.
Supported targets: chair, bed, toilet, couch, tv

Usage:
    python2.7 fsa.py

Output:
    task_fsa.yaml - FSA in YAML format ready for Python 3.9
"""

from __future__ import print_function
import sys
import os
import yaml

# Add lomap to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from lomap import Fsa


def bitmap_to_props(bitmap, props):
    """Convert bitmap to set of true propositions."""
    return set(p for p, bit in props.items() if bitmap & bit)


def export_fsa_to_yaml(fsa, output_file, formula_str):
    """
    Export FSA to a clean YAML format for Python 3.9.

    The YAML format is designed to be easy to use:
    - Load the file
    - Track current_state (start at initial_state)
    - When target found, look up transition and update state
    - Check if current_state is in accepting_states
    """
    props = dict(fsa.props)
    prop_names = sorted(props.keys())

    initial_state = list(fsa.init.keys())[0]
    accepting_states = sorted(list(fsa.final))
    all_states = sorted(list(fsa.g.nodes()))

    # Build clean transition list
    transitions = []
    for from_state in fsa.g.nodes():
        for _, to_state, data in fsa.g.out_edges(from_state, data=True):
            guard = data.get('guard', '')
            input_bitmaps = data.get('input', set())

            # For each input bitmap, record what propositions trigger this
            for bitmap in input_bitmaps:
                true_props = bitmap_to_props(bitmap, props)
                false_props = set(prop_names) - true_props

                transitions.append({
                    'from': from_state,
                    'to': to_state,
                    'guard_expr': guard,
                    'when_found': sorted(list(true_props)),
                    'when_not_found': sorted(list(false_props))
                })

    # Remove duplicate transitions (same from/to/when_found)
    seen = set()
    unique_transitions = []
    for t in transitions:
        key = (t['from'], t['to'], tuple(t['when_found']))
        if key not in seen:
            seen.add(key)
            unique_transitions.append(t)

    # Sort transitions for readability
    unique_transitions.sort(key=lambda t: (t['from'], t['to']))

    # Build the YAML structure
    fsa_data = {
        'fsa': {
            'name': 'Task FSA',
            'formula': formula_str,
            'description': 'Finite State Automaton for sequential target navigation',

            'propositions': prop_names,

            'states': all_states,
            'initial_state': initial_state,
            'accepting_states': accepting_states,

            'transitions': unique_transitions,

            'usage': {
                'description': 'How to use this FSA in Python 3.9',
                'steps': [
                    '1. Load this YAML file',
                    '2. Set current_state = initial_state',
                    '3. When robot finds a target, call transition(current_state, found_targets)',
                    '4. Update current_state to the returned next_state',
                    '5. Check if current_state in accepting_states to know if task is complete'
                ]
            }
        }
    }

    with open(output_file, 'w') as f:
        yaml.dump(fsa_data, f, default_flow_style=False, allow_unicode=True, sort_keys=False)

    return fsa_data

def main():
    print("=" * 60)
    print("FSA Generator for VLFM-LTL")
    print("=" * 60)

    # LTL Formula: Find toilet first, then find chair
    # Supported targets: chair, bed, toilet, couch, tv
    # formula = 'F bed'
    # formula = '(F bed) || (F tv) || (F chair) || (F couch) || (F toilet)' # case 0
    # formula = '(F(bed && F(tv && F couch)) || F(toilet && F chair))' # case 1
    # formula = 'F(tv && F toilet) || F(bed && F(chair && F(couch && F chair)))' # case 2
    # formula = 'F(chair && F(tv && F couch) || F(bed && F toilet))' # case 3
    # formula = 'F(chair && F(bed && F couch) || F(couch && F toilet))'  # case 4
    # formula = 'F(chair && F(bed && F couch) || F(couch && F toilet))'  # case 5
    # formula ='F(chair && F(tv && F couch)) && (!chair U tv) || F(toilet && F(couch && F(bed && F tv)))' # case 6
    # formula = '(F(chair && F tv) && (!chair U tv)) || (F(toilet && F(chair && F tv)) && (!chair U tv))' # case 7
    # formula = '(F(couch && F(toilet && F(bed && F chair))) || F(bed && (F couch || F toilet))) && (!couch U toilet) && (!bed U tv)'
    # formula = '(F(toilet && F couch) || F(chair && F(tv ))) && (!chair W couch)'
    formula = 'F(take_salt & F(open_salt & F(pour_salt)))'
    print("\nLTL Formula: {}".format(formula))
    print("Meaning: Find toilet first, then find chair")
    print("")

    # Generate FSA
    print("Generating FSA...")
    fsa = Fsa()
    try:
        fsa.from_formula(formula)
    except Exception as e:
        print("Error: {}".format(e))
        sys.exit(1)

    print("FSA generated!")
    print("  States: {}".format(list(fsa.g.nodes())))
    print("  Initial: {}".format(list(fsa.init.keys())))
    print("  Accepting: {}".format(list(fsa.final)))
    print("  Propositions: {}".format(sorted(fsa.props.keys())))
    print("")

    # Print FSA structure
    print("FSA Transitions:")
    print("-" * 40)
    for u, v, data in sorted(fsa.g.edges(data=True)):
        guard = data.get('guard', '')
        print("  {} -> {} [{}]".format(u, v, guard))
    print("")

    # Export to YAML
    output_file = 'task_fsa.yaml'
    print("Exporting to {}...".format(output_file))
    fsa_data = export_fsa_to_yaml(fsa, output_file, formula)
    print("Done!")

    # Show what was exported
    print("\n" + "=" * 60)
    print("YAML Preview:")
    print("=" * 60)
    with open(output_file, 'r') as f:
        print(f.read())


if __name__ == '__main__':
    main()
