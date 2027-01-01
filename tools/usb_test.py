"""Checks the "sim" build over USB:  python tools/usb_test.py COM3   (needs pyserial)"""
import sys, time, serial
def fnv(s):
    h = 0x811C9DC5
    for c in s.encode(): h = ((h ^ c) * 0x01000193) & 0xFFFFFFFF
    return '%08x' % h
port, fails = sys.argv[1], 0
def openp():
    for _ in range(40):
        try: return serial.Serial(port, 115200, timeout=0.2)
        except Exception: time.sleep(0.25)
    sys.exit('port not there')
def read(s, secs):
    end, buf = time.time() + secs, b''
    while time.time() < end: buf += s.read(4096)
    return [l for l in buf.decode(errors='replace').split('\n') if l]
def check(name, ok, info=''):
    global fails
    fails += not ok
    print('ok  ' if ok else 'FAIL', name, info)
s = openp(); s.write(f'P{fnv("0,0,010C,0")};0,0,010C,0\n'.encode()); read(s, 1)      # another list first, so that it starts afresh
L = '0,0,010C0D110B,0;0,0,0105,1000;5F2,6F2,2104,0;5F0,6F0,2106,250;0,0,015C,2000;7E0,7E8,221234,500'
s.write(f'P{fnv(L)};{L}\n'.encode()); r = read(s, 6)
st = [l for l in r if l.startswith('# car')][-1]; print(st)
check('list taken', 'cfg=' + fnv(L) in st and 'items=6' in st); check('car found', 'state=ok' in st and 'bus=500/11' in st)
o = [l.strip().split(',') for l in r if l.startswith('O,')]; by = lambda q: [x for x in o if x[3] == q]
fast = by('010C0D110B'); check('several PIDs in one answer', len(fast) > 30 and all(x[4].startswith('410C') and len(x[4]) == 20 for x in fast), f'{len(fast)/6:.0f}/s')
w = by('2104'); check('"wait" then 20 bytes in parts', len(w) > 30 and all(len(x[4]) == 44 and x[4].startswith('6104') for x in w), f'{len(w)/6:.0f}/s')
lg = by('2106'); check('112 bytes in 16 parts', len(lg) > 8 and all(x[4] == '6106' + ''.join('%02X' % i for i in range(2, 112)) for x in lg), len(lg))
check('slow ones on time', 4 <= len(by('0105')) <= 7, len(by('0105')))
no = by('015C'); check('no answer: said once, then left alone', len(no) == 1 and no[0][4] == '', no)
rf = by('221234'); check('refusal passed on once', len(rf) == 1 and rf[0][4] == '7F2211', rf)
ages = [int(x[1]) for x in o if x[4]]; check('ages small', max(ages) < 60000, f'max {max(ages)} us')
s.write(b'Q0,0,0902\nQ0,0,03\nQ0,0,04\nQ0,0,14FF00\nQ7E0,7E8,2E123400\nQ0,0,1089\n'); r = read(s, 2)
check('VIN', any(',0902,490201415045585331' in l for l in r)); check('fault codes', any(',03,430201330420' in l for l in r))
check('writing, clearing and sessions refused', sum('refused' in l for l in r) == 4 and not any(',04,' in l or ',2E' in l or ',1089' in l for l in r))
M = '0,0,010C,0;6F129,629F1,22DBE4,0;6F112,612F1,224408,0;6F129,629F1,22DC98,250;6F112,612F1,224A4B,250;6F112,612F1,221234,500;6F130,630F1,22DB99,500'
def run(M, secs):
    s.write(f'P{fnv(M)};{M}\n'.encode()); r = read(s, secs); o = [l.strip().split(',') for l in r if l.startswith('O,') and l.count(',') == 5]
    return r, o, lambda q: [x for x in o if x[3] == q]
r, o, of = run(M, 5)
check('BMW: wheel speeds in two parts', len(of('22DBE4')) > 20 and all(x[2] == '6F129' and len(x[4]) == 22 and x[4].startswith('62DBE4') for x in of('22DBE4')), len(of('22DBE4')))
check('BMW: "wait", then one frame', len(of('224408')) > 20 and all(x[4] == '624408039D' for x in of('224408')), len(of('224408')))
check('BMW: 23 bytes in parts', len(of('22DC98')) > 5 and all(x[4] == '62DC98' + ''.join('%02X' % i for i in range(3, 23)) for x in of('22DC98')), len(of('22DC98')))
check('BMW: 7 bytes need two frames', len(of('224A4B')) > 5 and all(x[4] == '624A4B03040506' for x in of('224A4B')), len(of('224A4B')))
check('BMW: refusal once, silence once', [x[4] for x in of('221234')] == ['7F2231'] and [x[4] for x in of('22DB99')] == [''], of('221234') + of('22DB99'))
check('BMW: the engine still answers the standard way', len(of('010C')) > 20, len(of('010C')))
# several computers side by side, and long questions
ONE, SIX, TEN = '224807', '22480742054A2D4AB058BA5813', '22480742054A2D4AB058BA5813580F44084A4B4201'
r, o, of = run(f'6F112,612F1,{ONE},0;6F129,629F1,22DBE4,0;6F118,618F1,22DA2A,0', 5); n = [len(of(q)) / 5 for q in (ONE, '22DBE4', '22DA2A')]
check('says how long it took', all(15 <= int(x[5]) / 10 <= 60 for x in of(ONE) if x[4]), of(ONE)[3][5])
check('three computers at the same time', n[0] > 25 and n[1] > 18 and n[2] > 35, '%.0f + %.0f + %.0f a second' % tuple(n))
r, o, of = run(f'6F112,612F1,{SIX},0;6F112,612F1,{TEN},500;6F129,629F1,22DBE4,0', 5); x6, x10 = of(SIX), of(TEN)
check('six numbers in one question', len(x6) > 50 and all(len(x[4]) == 2 + 12 * 2 + 11 * 2 and x[4][6:].startswith(x[4][6:10] + '4205324D4A2D2FD24AB0645958BA02BD58132B') for x in x6), f'{len(x6)/5:.0f}/s')
check('ten numbers, 21 bytes long', len(x10) >= 6 and all(x[4].endswith('580F9E4408039D4A4B030405064201' + ''.join('%02X' % (0xA0 + i) for i in range(19))) for x in x10), len(x10))
r, o, of = run(f'6F112,612F1,224411,300;6F112,612F1,{ONE},0;6F112,612F1,224205,0', 5); other = of(ONE) + of('224205')
check('a late answer is not taken for the next question\'s', len(other) > 50 and all(x[4][2:6] == x[3][2:6] for x in other if x[4]) and all(x[4] in ('', '6244110' + '1') for x in of('224411')), len(other))
long = '22' + '4807' * 12
s.write(f'Q6F112,612,224408\nQ6F112,612F1,2E123400\nQ6F112,612F1,{long}\nQ6F1,612F1,224408\nQ7DF,7E8,010C0D0B04050F1142\nQ6F112,612F1,{TEN}\n'.encode()); r = read(s, 1.5)
check('BMW: wrong addresses, writing and too long refused', sum('refused' in l for l in r) == 5, [l for l in r if 'refused' in l])
check('a long question asked once', any(f',{TEN},62' in l for l in r))
s.write(f'P00000000;{L}\nPxyz\nQ\nQ,,\nQ0,0,01zz\nP{fnv("0,0,04,0")};0,0,04,0\n'.encode()); r = read(s, 2.2); st = [l for l in r if l.startswith('# car fw')][-1]
check('damaged list refused, a clearing item never runs', any('damaged' in l for l in r) and 'items=0' in st, st)
s.write(f'P{fnv(L)};{L}\n'.encode()); read(s, 1)
s.setDTR(False); s.setRTS(True); time.sleep(0.2); s.setRTS(False); s.close(); time.sleep(1.5); s = openp(); r = read(s, 5)
st = [l for l in r if l.startswith('# car fw')]; o = [l for l in r if l.startswith('O,') and '6104' in l]
check('after a restart it asks by itself', bool(st) and 'cfg=' + fnv(L) in st[-1] and len(o) > 10, st[-1] if st else r[:3])
print('FAILED' if fails else 'all good'); sys.exit(fails)
