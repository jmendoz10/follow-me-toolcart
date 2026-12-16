import 'package:flutter_test/flutter_test.dart';
import 'package:sharkchair_remote/control_protocol.dart';

void main() {
  test('mode acknowledgements are valid even when camera has no target', () {
    for (final state in ['CAMERA WAIT', 'TARGET LOST', 'CAM READY', 'CAM PAUSED', 'FOLLOWING', 'CENTERING', 'FAULT']) {
      final r = ControlReport.tryParse('!C3S1$state')!;
      expect(r.mode, 'C');
      expect(r.level, 3);
      expect(r.state, state);
      expect(r.protection, isTrue);
    }
  });
  test('all five speed levels round trip in camera mode', () {
    for (var level = 1; level <= 5; level++) {
      expect(ControlReport.tryParse('!C${level}S1CAM READY')?.level, level);
    }
    expect(ControlReport.tryParse('!C5S1CHECKING CENTER')?.state, 'CHECKING CENTER');
  });
  test('reject invalid protection-aware reports', () {
    for (final packet in ['READY', '!C0A1READY', '!C6A1READY', '!X1A1READY', '!C1Z1READY', '!C1A2READY', '!C1A1', '!C1A1THIS IS WAY TOO LONG']) {
      expect(ControlReport.tryParse(packet), isNull);
    }
  });
  test('camera speed controls are allowed only in stationary states', () {
    for (final state in ['CAMERA WAIT','CAM READY','TARGET LOST','CAM PAUSED']) {
      expect(stationarySpeedAllowed('C', state), isTrue);
    }
    for (final state in ['FOLLOWING','SLOWING','CENTERING','CHECKING CENTER','FAULT','RESTRICTED','IDLE']) {
      expect(stationarySpeedAllowed('C', state), isFalse);
    }
    expect(stationarySpeedAllowed('A','READY'), isTrue);
    expect(stationarySpeedAllowed('J','JOY READY'), isTrue);
    expect(stationarySpeedAllowed('A','CAM READY'), isFalse);
  });
  test('late automatic APP release cannot disarm camera', () {
    expect(allowAppRelease(1,1,'A',null,true), isTrue);
    expect(allowAppRelease(1,2,'A','C',true), isFalse);
    expect(allowAppRelease(1,1,'C',null,true), isFalse);
    expect(allowAppRelease(1,1,'A','C',true), isFalse);
    expect(allowAppRelease(1,1,'A',null,false), isFalse);
  });
}
