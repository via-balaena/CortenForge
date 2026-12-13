#!/usr/bin/env python3
"""Write MuJoCo 3.5.0's flex hierarchy nodes for the census docs whose golden predates them.

Run it with the oracle's own interpreter, as gen_census_golden.py:

    <workdir>/venv/bin/python -I sim/L0/tests/scripts/gen_census_flex_bvh.py \\
        sim/L0/tests/assets/census/docs sim/L0/tests/assets/census/golden \\
        sim/L0/tests/assets/census/flex_bvh.json

A golden's model holds the three fields gen_census_golden.py's
fields_since_rl12e2 writes since Rigid-loading RL-12e2: flex_bvh_child,
flex_bvh_depth and flex_bvh_nodeid. The goldens written before it are
append-only and never rewritten, so for every golden that loads ("ok"), has
nflex > 0, and does not hold flex_bvh_child, this script writes its three lists
once into flex_bvh.json (a golden with nflex == 0 has empty lists and needs no
entry).

Each doc is loaded in a child process of its own, as gen_census_fields.py
loads it. It refuses an interpreter that is not the oracle golden/meta.json
names, and an existing output file (the file is append-only like the golden:
never rewritten).

    {"oracle": <golden/meta.json's oracle>, "fields": [<name>, ...],
     "docs": {"<id>": [<value>, ...]}, "stops": {"<id>": <signal>}}
"""
import json
import os
import sys

import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_census_golden import TESTS, fields_since_rl12e2, finite_or_string, ints, oracle  # noqa: E402


def flex_bvh_in_child(text):
    """("ok", (nflex, elemnum, fields)) for `text` in a forked child; ("stops", signal) on a signal."""
    read, write = os.pipe()
    pid = os.fork()
    if pid == 0:
        os.close(read)
        code = 0
        try:
            m = mujoco.MjModel.from_xml_string(text)
            payload = {
                'nflex': int(m.nflex),
                'flex_elemnum': ints(m.flex_elemnum),
                'fields': finite_or_string(fields_since_rl12e2(m)),
            }
            out = json.dumps(payload, separators=(',', ':'))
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
    names = ['flex_bvh_child', 'flex_bvh_depth', 'flex_bvh_nodeid']
    entries, stops = {}, {}
    for name in sorted(os.listdir(golden)):
        if not name.endswith('.json') or name == 'meta.json':
            continue
        with open(os.path.join(golden, name)) as f:
            record = json.load(f)
        if record.get('status') != 'ok':
            continue
        model = record['model']
        if 'flex_bvh_child' in model or model.get('nflex', 0) == 0:
            continue
        doc = name[:-len('.json')]
        with open(os.path.join(docs, doc + '.xml'), encoding='utf-8') as f:
            outcome, payload = flex_bvh_in_child(f.read())
        if outcome == 'stops':
            stops[doc] = payload
            continue
        if outcome == 'refused':
            sys.exit(f'{doc}: its child fails, and its golden loads: {payload}')
        if (payload['nflex'], payload['flex_elemnum']) != (model['nflex'], model['flex_elemnum']):
            sys.exit(f'{doc}: the oracle gives nflex={payload["nflex"]} elemnum={payload["flex_elemnum"]}, '
                     f'its golden {model["nflex"]} and {model["flex_elemnum"]}')
        fields = payload['fields']
        if list(fields) != names:
            sys.exit(f'{doc}: fields {list(fields)}, expected {names}')
        entries[doc] = [fields[n] for n in names]
    with open(out, 'w') as f:
        f.write(json.dumps({'oracle': blessed, 'fields': names, 'docs': entries, 'stops': stops},
                           separators=(',', ':'), sort_keys=True) + '\n')
    print(f'{len(entries)} docs, {len(stops)} stopping {sorted(stops.items())} -> {out}')


if __name__ == '__main__':
    main()
