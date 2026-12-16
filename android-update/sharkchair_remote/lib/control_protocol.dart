/// Pure status parsing and UI gating, matching ESP32 protection-aware BLE reports.
class ControlReport {
  const ControlReport(this.mode, this.level, this.fuel, this.protection, this.state);
  final String mode, state;
  final int level, fuel;
  final bool protection;

  static ControlReport? tryParse(String text) {
    if (!text.startsWith('!') || text.length < 6 || text.length > 20) return null;
    final mode = text[1];
    final level = text.codeUnitAt(2) - 48;
    final fuel = text.codeUnitAt(3) - 65;
    if (!(const ['A', 'J', 'C']).contains(mode) || level < 1 || level > 5 ||
        fuel < 0 || fuel > 19 || !(const ['0', '1']).contains(text[4])) return null;
    return ControlReport(mode, level, fuel, text[4] == '1', text.substring(5));
  }
}

bool stationarySpeedAllowed(String? mode, String state) {
  if (mode == 'C') {
    return const ['CAMERA WAIT', 'CAM READY', 'TARGET LOST', 'CAM PAUSED'].contains(state);
  }
  return (mode == 'A' && state == 'READY') || (mode == 'J' && state == 'JOY READY');
}

bool allowAppRelease(int queuedEpoch, int currentEpoch, String? mode,
    String? pendingMode, bool current) =>
    queuedEpoch == currentEpoch && current && mode == 'A' &&
    (pendingMode == null || pendingMode == 'A');
