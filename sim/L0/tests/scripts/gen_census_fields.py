#!/usr/bin/env python3
"""Write MuJoCo 3.5.0's model fields for the census docs whose golden predates them.

Run it with the oracle's own interpreter, as gen_census_golden.py:

    <workdir>/venv/bin/python -I sim/L0/tests/scripts/gen_census_fields.py \\
        sim/L0/tests/assets/census/docs sim/L0/tests/assets/census/golden \\
        sim/L0/tests/assets/census/fields.json

A golden's model holds the fields gen_census_golden.py's fields_since_rl12e
writes since Rigid-loading RL-12e: the bodies' and actuators' addresses, each
geom's mesh or height field, the contact pairs, the height fields, the stored
control and force ranges, the tendon wraps, and the bounding-volume
hierarchies' counts, addresses and the bodies' nodes. The goldens written
before it are append-only and never rewritten, so their fields live in one
file beside them, written once, by this script, as gen_census_bounds.py wrote
bounds.json: for every golden that loads ("ok") and does not hold them (the
first, body_jntadr, tells), the doc loaded as gen_census_golden.py loads it
(from its text, in sim/L0/tests), and the fields as fields_since_rl12e writes
them.

Each doc is loaded in a child process of its own. A doc whose child dies by a
signal is listed under "stops" with the signal and has no fields (not a
golden's "stops" status, where MuJoCo loads a doc and stops in its run).
Whether it dies can vary from run to run: the one doc listed,
7da4968b475ce7a6, whose golden loads, died in the run that wrote the file and
loads in others (what differs is not isolated); so the census refuses a stopped
doc this crate loads. A doc whose child fails otherwise, though its golden
loads, ends the run. It refuses an interpreter that is not the oracle
golden/meta.json names, and an existing output file (the file is append-only
like the golden: never rewritten).

The file names the fields once, and gives each doc's values in that order:

    {"oracle": <golden/meta.json's oracle>, "fields": [<name>, ...],
     "docs": {"<id>": [<value>, ...]}, "stops": {"<id>": <signal>}}
"""
import json
import os
import sys

import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_census_golden import TESTS, fields_since_rl12e, finite_or_string, oracle  # noqa: E402


def fields_in_child(text):
    """("ok", fields) for the doc `text`, loaded in a forked child; ("stops", signal) if the child dies by one."""
    read, write = os.pipe()
    pid = os.fork()
    if pid == 0:
        os.close(read)
        code = 0
        try:
            m = mujoco.MjModel.from_xml_string(text)
            out = json.dumps(finite_or_string(fields_since_rl12e(m)), separators=(',', ':'))
        except Exception as e:  # noqa: BLE001 — the parent stops the run with its words
            out, code = f'{type(e).__name__}: {e}', 1
        with os.fdopen(write, 'w') as f:
            f.write(out)
        os._exit(code)
    os.close(write)
    with os.fdopen(read) as f:
        out = f.read()
    _, status = os.waitpid(pid, 0)
    if os.WIFSIGNALED(status):
        return 'stops', os.WTERMSIG(status)
    if os.WEXITSTATUS(status) != 0:
        return 'refused', out
    return 'ok', json.loads(out)


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    docs, golden, out = (os.path.abspath(p) for p in sys.argv[1:])
    if os.path.exists(out):
        sys.exit(f'{out} exists: it is written once and never rewritten')
    os.chdir(TESTS)
    built = oracle()
    with open(os.path.join(golden, 'meta.json')) as f:
        blessed = json.load(f)['oracle']
    if blessed != built:
        sys.exit(f'{golden} was blessed by the oracle {blessed}; this one is {built}')
    names, entries, stops = None, {}, {}
    for name in sorted(os.listdir(golden)):
        if not name.endswith('.json') or name == 'meta.json':
            continue
        with open(os.path.join(golden, name)) as f:
            record = json.load(f)
        if record.get('status') != 'ok' or 'body_jntadr' in record['model']:
            continue
        doc = name[:-len('.json')]
        with open(os.path.join(docs, doc + '.xml'), encoding='utf-8') as f:
            outcome, fields = fields_in_child(f.read())
        if outcome == 'stops':
            stops[doc] = fields
            continue
        if outcome == 'refused':
            sys.exit(f'{doc}: its child fails (the oracle refuses it, or fields_since_rl12e fails on it), '
                     f'and its golden loads: {fields}')
        model = record['model']
        if (len(fields['body_jntadr']), len(fields['actuator_actadr'])) != (model['nbody'], model['nu']):
            sys.exit(f'{doc}: the oracle gives {len(fields["body_jntadr"])} bodies and '
                     f'{len(fields["actuator_actadr"])} actuators, its golden {model["nbody"]} and {model["nu"]}')
        names = names or list(fields)
        if list(fields) != names:
            sys.exit(f'{doc}: fields {list(fields)}, the first doc {names}')
        entries[doc] = [fields[n] for n in names]
    with open(out, 'w') as f:
        f.write(json.dumps({'oracle': blessed, 'fields': names, 'docs': entries, 'stops': stops},
                           separators=(',', ':'), sort_keys=True) + '\n')
    print(f'{len(entries)} docs, {len(stops)} stopping {sorted(stops.items())} -> {out}')


if __name__ == '__main__':
    main()
