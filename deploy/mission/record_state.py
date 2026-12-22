"""Record 50 Hz /api/state snapshots on the robot's Raspberry Pi.

Run on the Pi with root (reads the mission password from
/etc/xbot/mission.toml) while the operator performs a bench run:

    python3 /tmp/record_state.py

The script writes /tmp/xbot-state-record.jsonl until stopped with SIGTERM or
the 20 minute cap is reached. Stop it with:

    sudo pkill -TERM -f '^python3 /tmp/record_state.py$'

Then copy /tmp/xbot-state-record.jsonl to the workstation for analysis.
"""

import http.client
import json
import re
import ssl
import time

CFG = open('/etc/xbot/mission.toml').read()
PW = re.search(r'^password\s*=\s*"([^"]+)"', CFG, re.M).group(1)
CTX = ssl._create_unverified_context()
HOST = '127.0.0.1'
PERIOD = 0.02
OUT = '/tmp/xbot-state-record.jsonl'
MAX_SECONDS = 1200.0

conn = http.client.HTTPSConnection(HOST, 443, context=CTX, timeout=2)
conn.request(
    'POST',
    '/api/login',
    json.dumps({'password': PW}),
    {'Content-Type': 'application/json'},
)
response = conn.getresponse()
response.read()
cookie = response.getheader('Set-Cookie')
if not cookie:
    raise RuntimeError('login returned no session cookie')
cookie = cookie.split(';', 1)[0]

start = time.monotonic()
next_t = start
with open(OUT, 'w') as out:
    while time.monotonic() - start < MAX_SECONDS:
        t0 = time.monotonic()
        try:
            conn.request('GET', '/api/state', headers={'Cookie': cookie})
            response = conn.getresponse()
            data = response.read()
            if response.status == 200:
                out.write(json.dumps({
                    'received_ms': int(t0 * 1000),
                    'state': json.loads(data),
                }) + '\n')
        except Exception as error:
            out.write(json.dumps({
                'received_ms': int(t0 * 1000),
                'error': repr(error),
            }) + '\n')
        next_t += PERIOD
        sleep = next_t - time.monotonic()
        if sleep > 0:
            time.sleep(sleep)
        else:
            next_t = time.monotonic()
