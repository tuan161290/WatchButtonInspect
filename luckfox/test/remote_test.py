"""What a viewer may do with the machine, locked and unlocked. Run by remote_test.sh; one part a process."""
import os, sys
sys.path.insert(0, os.environ['W'])
from remote_rfb import *
OUT = os.environ['OUT'] + '/'
RED, BLUE = (196, 43, 28), (0, 95, 184)
BADGE = (510, 33)
part = sys.argv[1]
c = start()

def note(r, name):   # refused: nothing got through
    check(name + ': refused', not [x for x in r if not x.startswith(('dialog', 'strip'))] and 'refused' in log()[MARK[0]:], r)
def unlock(pic=None, button=RED):   # RED: "This time", BLUE: "Always"
    n = len(log()); r = lclick(*BADGE); a = box(c, button)
    check('tap on the badge at the machine asks', a is not None and 'Let the PC' in log()[n:], r)
    if pic: c.png(OUT + pic)
    lclick(*a); c.settle(); ok = 'unlocked at the machine' in log()
    check('unlocked', ok); time.sleep(3.2)   # the machine's touch goes first for 3 s
def try_auto(name, works):
    for k, xy, want in (('START', (972, 667), 'inspect_run'), ('RESET', (776, 667), 'inspect_reset')):
        r = rclick(c, *xy)
        if works: check(f'{name} {k}: works', any(want in x for x in r), r)
        else: note(r, f'{name} {k}')
    r = rclick(c, 613, 667); a = box(c, BLUE) or box(c, RED)
    r = rclick(c, *a) if a else r
    if works: check(f'{name} INIT: works', any('inspect_run' in x for x in r), r)
    else: note(r, f'{name} INIT')

if part == 'locked':
    cmd('insp auto'); cmd('page main'); c.settle(); c.png(OUT + 'locked.png')
    try_auto('locked', False); c.settle(); c.png(OUT + 'locked_note.png')
    n = len(log()); rclick(c, *BADGE); c.settle()
    check('the viewer cannot open the question', 'Let the PC' not in log()[n:] and 'unlocked' not in log()); c.png(OUT + 'here_note.png')
    lclick(*BADGE); time.sleep(3.2); a = box(c, RED); rclick(c, *a)
    check('nor answer the one asked at the machine', 'unlocked' not in log())
    rclick(c, a[0] + 290, a[1]); time.sleep(.3)   # the question stays for the one at the machine; Cancel works from here too
    check('Cancel closes it', box(c, RED) is None); try_auto('still locked', False)
elif part == 'unlock':
    cmd('insp auto'); cmd('page main'); c.settle(); unlock('question.png'); c.png(OUT + 'unlocked.png')
    try_auto('unlocked', True)
    r = rclick(c, 1163, 667); check('STOP', 'refused' not in ' '.join(r), r)
    cmd('insp manual'); r = rclick(c, 157, 33); check('unlocked AUTO: works', any('auto_set 1' in x for x in r), r)
    cmd('insp manual'); cmd('page jog'); c.settle()
    for k, xy, want in (('All Servo On', (736, 115), 'All servos are on'), ('All Servo Off', (1048, 115), 'code 1 '), ('Reset', (391, 531), 'code 2 '),
                        ('Clamp all', (551, 618), 'inspect_hold 1'), ('X out step', (672, 488), 'code 7'), ('X in step', (1097, 488), 'code 7')):
        r = rclick(c, *xy); a = box(c, BLUE) if any('dialog' in x for x in r) else None
        r = rclick(c, *a) if a else r
        check(f'unlocked {k}: works', any(want in x for x in r), r)
elif part == 'never':
    cmd('insp manual'); cmd('page jog'); c.settle(); unlock()
    rclick(c, 823, 195); c.settle(); r = rclick(c, 672, 488, hold=1.0)   # Continuous
    check('jog while held: refused', not any('dir 1' in x or 'dir -1' in x for x in r), r); c.settle(); c.png(OUT + 'step_note.png')
    r = lclick(672, 488, hold=.6); check('the same at the machine: works', any('code 5' in x and 'dir 0' not in x for x in r), r)
    time.sleep(3.2); r = rclick(c, 1213, 618)
    check('phone sensor: refused', not any('panel_cfg_set' in x for x in r), r)
    r = rclick(c, 432, 615); check('STOP: works', any('code 3' in x or 'Stopped' in x for x in r), r)
    cmd('page io'); c.settle(); n = len(log()); r = rclick(c, 1187, 115); a = box(c, BLUE) or box(c, RED); r = rclick(c, *a) if a else r
    c.png(OUT + 'io.png'); check('forced outputs: refused', not any('panel_force' in x for x in r) and 'refused' in log()[n:], r)
elif part == 'relock':
    cmd('insp auto'); cmd('page main'); c.settle(); unlock(); try_auto('unlocked', True)
    rclick(c, *BADGE); check('tap on the badge locks', 'locked again: tapped' in log()); try_auto('after the tap', False)
    time.sleep(.5); unlock(); open('/run/emg', 'w').close(); time.sleep(1.2)
    check('emergency stop locks', 'locked again: emergency' in log()); os.remove('/run/emg'); time.sleep(.6); try_auto('after the emergency stop', False)
    unlock(); c.close(); time.sleep(.25); c = Rfb('remote12'); c.settle(); try_auto('another connection', False)
    check('the connection gone locks', 'locked again: the viewer is gone' in log()); c.png(OUT + 'relocked.png')
elif part == 'idle':
    cmd('insp auto'); cmd('page main'); c.settle(); unlock(); try_auto('unlocked', True)
    for _ in range(3): time.sleep(2.5); rclick(c, 1100, 600)
    check('in use: stays unlocked', 'locked again' not in log()); time.sleep(7)
    check('not used: locks', 'locked again: not used' in log()); try_auto('after the time', False)
elif part == 'always':
    cmd('insp auto'); cmd('page main'); c.settle(); n = len(log()); lclick(*BADGE); time.sleep(3.2); a = box(c, BLUE); rclick(c, *a)
    check('the viewer cannot choose Always', 'unlocked' not in log()[n:]); time.sleep(.3)
    lclick(*a); c.settle(); check('Always, at the machine', 'may work it, always' in log()); time.sleep(3.2); try_auto('always', True)
    time.sleep(7.5); check('not used for a time: stays open', 'locked again' not in log()); try_auto('after the time', True)
    c.close(); time.sleep(1); c = Rfb('remote12'); c.settle(); time.sleep(.8)
    check('open for the next connection', 'open for this viewer' in log()); try_auto('another connection', True); c.png(OUT + 'always.png')
    open('/run/emg_err', 'w').close(); open('/run/emg', 'w').close(); time.sleep(1.2); check('emergency stop locks', 'locked again: emergency' in log())
    note(rclick(c, 972, 667), 'emergency stop START'); os.remove('/run/emg'); time.sleep(1.2); try_auto('stop released, no RESET yet', False); c.settle(); c.png(OUT + 'always_emg.png')
    os.remove('/run/emg_err'); time.sleep(1.2); try_auto('after RESET at the machine', True)
elif part == 'restarted':
    cmd('insp auto'); cmd('page main'); c.settle(); time.sleep(.8)
    check('after a restart: open without asking', 'open for this viewer' in log()); try_auto('after a restart', True)
    lclick(*BADGE); c.settle(); check('tap on the badge locks', 'locked again: tapped' in log()); time.sleep(3.2)
    c.close(); time.sleep(1); c = Rfb('remote12'); c.settle(); time.sleep(.8); try_auto('ended by the tap', False)
done()
