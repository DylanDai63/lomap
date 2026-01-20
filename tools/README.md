# FSA Generator Tools for VLFM-LTL Integration

This directory contains tools for generating Finite State Automata (FSA) from LTL formulas
and using them in Python 3.9 projects.

**Supported targets:** chair, bed, toilet, couch, tv

## Overview

```
┌─────────────────────────────────────────────────────────────────┐
│                   LOMAP (Python 2.7)                            │
│                                                                 │
│   LTL Formula  ──►  generate_fsa.py  ──►  task_fsa.yaml        │
│                     example_5targets.py                         │
└─────────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                   VLFM-LTL (Python 3.9)                         │
│                                                                 │
│   task_fsa.yaml  ──►  fsa_runner_py3.py  ──►  Robot Control    │
│                                                                 │
│   - Load FSA                                                    │
│   - Track current state                                         │
│   - should_stop_for_target(target) → True/False                │
│   - update(found_targets) → state transition                    │
│   - is_task_complete() → True/False                            │
└─────────────────────────────────────────────────────────────────┘
```

## Files

| File | Python | Purpose |
|------|--------|---------|
| `generate_fsa.py` | 2.7 | Command-line tool to generate FSA from any LTL formula |
| `example_5targets.py` | 2.7 | Example script for 5-target navigation task |
| `fsa_runner_py3.py` | 3.9 | FSA loader and runner for vlfm-ltl project |
| `task_fsa.yaml` | - | Generated FSA file (output) |

## Quick Start

### Step 1: Generate FSA (Python 2.7 with lomap)

```bash
# Option A: Use the example script
cd /path/to/lomap/tools
python2.7 example_5targets.py

# Option B: Use the command-line tool with custom formula
python2.7 generate_fsa.py --formula "F(chair && F(bed && F toilet))" --output task_fsa.yaml -v
```

### Step 2: Copy files to vlfm-ltl project (Python 3.9)

```bash
# Copy the FSA runner and generated YAML to your project
cp fsa_runner_py3.py /path/to/vlfm-ltl/
cp task_fsa.yaml /path/to/vlfm-ltl/
```

### Step 3: Use in vlfm-ltl

```python
# In your vlfm-ltl code:
from fsa_runner_py3 import FSARunner, should_stop_for_target, update_fsa, is_task_complete

# Initialize (do this once at startup)
fsa = FSARunner("task_fsa.yaml")

# During navigation, check if robot should stop for a detected target
if should_stop_for_target("chair"):
    print("Found chair! This is a required target.")
    update_fsa("chair")

# Check if task is complete
if is_task_complete():
    print("All targets found! Task complete.")
```

## LTL Formula Examples

| Task | LTL Formula |
|------|-------------|
| Find A, then B, then C (in order) | `F(A && F(B && F C))` |
| Find all 5 targets (any order) | `F A && F B && F C && F D && F E` |
| Find A first, then rest (any order) | `F(A && (F B && F C && F D))` |
| Find A or B | `F A \|\| F B` |
| Find A and never visit B | `F A && G !B` |

## YAML Output Format

```yaml
fsa:
  name: Task FSA
  formula: "F(chair && F(bed && F toilet))"
  propositions:
    - bed
    - chair
    - toilet
  states:
    - T0_init
    - T0_S1
    - T0_S2
    - accept_all
  initial_state: T0_init
  accepting_states:
    - accept_all
  transitions:
    - from: T0_init
      to: T0_S1
      when_found: [chair]
      when_not_found: [bed, toilet]
    - from: T0_S1
      to: T0_S2
      when_found: [bed]
      when_not_found: [toilet]
    # ... more transitions
```

## Integration with automata.py

The `fsa_runner_py3.py` provides a drop-in replacement for `automata.py`:

**Old automata.py:**
```python
def should_stop_for_target(target: str) -> bool:
    if target == "bed":
        return False  # Hardcoded!
    if target == "chair":
        return False
    # ...
```

**New fsa_runner_py3.py:**
```python
from fsa_runner_py3 import should_stop_for_target

# Now it's automatic based on the FSA!
# Returns True if target advances the FSA, False otherwise
result = should_stop_for_target("chair")
```

## Workflow for Multiple Episodes

```python
from fsa_runner_py3 import FSARunner

fsa = FSARunner("task_fsa.yaml")

while not fsa.is_task_complete():
    # VLFM exploration step
    detected_target = vlfm_explore()  # Your exploration function

    if detected_target and fsa.should_stop_for_target(detected_target):
        print(f"Found required target: {detected_target}")
        fsa.update({detected_target})
        print(f"New state: {fsa.current_state}")
        print(f"Next targets needed: {fsa.get_required_targets()}")

print("Task complete!")
print(f"History: {fsa.history}")
```

## Customization

Edit `example_5targets.py` to change:
- The list of targets (propositions)
- The LTL formula
- The output file name

Then regenerate the YAML and copy to vlfm-ltl.
