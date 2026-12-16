import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/material.dart';
import 'package:flutter_blue_plus/flutter_blue_plus.dart';
import 'package:permission_handler/permission_handler.dart';
import 'control_protocol.dart';

const appName = 'Follow Me Toolcart';
const sharkDeviceName = 'SharkChair';

const sharkServiceUuid = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const sharkRxUuid = '6e400002-b5a3-f393-e0a9-e50e24dcca9e'; // Phone -> ESP32
const sharkTxUuid = '6e400003-b5a3-f393-e0a9-e50e24dcca9e'; // ESP32 -> Phone

void main() {
  runApp(const SharkChairApp());
}

class SharkChairApp extends StatelessWidget {
  const SharkChairApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: appName,
      debugShowCheckedModeBanner: false,
      theme: ThemeData(
        colorScheme: ColorScheme.fromSeed(seedColor: const Color(0xff76bf96), brightness: Brightness.dark),
        useMaterial3: true,
      ),
      home: const SharkRemotePage(),
    );
  }
}

class SharkRemotePage extends StatefulWidget {
  const SharkRemotePage({super.key});

  @override
  State<SharkRemotePage> createState() => _SharkRemotePageState();
}

class _SharkRemotePageState extends State<SharkRemotePage>
    with WidgetsBindingObserver {
  BluetoothDevice? _device;
  BluetoothCharacteristic? _rxCharacteristic;
  BluetoothCharacteristic? _txCharacteristic;

  StreamSubscription<List<ScanResult>>? _scanSub;
  StreamSubscription<BluetoothConnectionState>? _connectionSub;
  StreamSubscription<List<int>>? _notifySub;

  bool _connecting = false;
  bool _connected = false;
  String _status = 'Disconnected';
  String _remote = '';
  String? _mode; // Confirmed by ESP32: A = phone/serial, J = onboard joystick, C = camera tracking.
  String? _pendingMode;
  int _modeRequestedAt = 0;
  int _modeEpoch = 0;
  int? _pendingSpeed;
  int _speedRequestedAt = 0;
  bool _probePending = false;
  int _nextModeProbe = 0;
  final List<String> _events = [];
  String _lastPacket = 'None';
  int _validReports = 0;
  int _invalidReports = 0;
  bool _protectionEnabled = true;
  bool? _pendingProtection;
  int _protectionRequestedAt = 0;
  int _level = 1;
  int? _battery;
  DateTime? _lastReport;
  final _clock = Stopwatch()..start();
  int _reportTick = -10000;
  int _nextProbe = 0;
  bool _current = false;
  bool _foreground = true;
  Offset _stick = Offset.zero;
  int? _pointer;
  bool _moving = false;
  bool _awaitLift = false;
  int _motionGen = 0;
  bool _axisPending = false;
  Timer? _timer;
  Future<void> _writes = Future<void>.value();

  void _log(String message) {
    final event = '${_clock.elapsedMilliseconds}ms $message';
    debugPrint('Toolcart: $event');
    _events.add(event);
    if (_events.length > 30) _events.removeAt(0);
  }

  void _showDiagnostics() {
    final age = _lastReport == null ? 'none' :
        '${_clock.elapsedMilliseconds - _reportTick} ms';
    final details = [
      'BLE link: ${_connected ? "connected" : "disconnected"}',
      'Status: $_status | ESP32: $_remote',
      'Mode: $_mode | requested: $_pendingMode',
      'Speed: $_level | requested: $_pendingSpeed',
      'Last valid report age: $age',
      'Valid/invalid reports: $_validReports/$_invalidReports',
      'Last packet: $_lastPacket',
      '', ..._events.reversed,
    ].join('\n');
    showDialog<void>(context: context, builder: (context) => AlertDialog(
      title: const Text('Connection diagnostics'),
      content: SingleChildScrollView(child: SelectableText(details)),
      actions: [TextButton(onPressed: () => Navigator.pop(context), child: const Text('Close'))],
    ));
  }

  @override
  void initState() {
    super.initState();
    WidgetsBinding.instance.addObserver(this);
    _timer = Timer.periodic(const Duration(milliseconds: 90), (_) => _refresh());
  }

  @override
  void dispose() {
    WidgetsBinding.instance.removeObserver(this);
    _timer?.cancel();
    _invalidate();
    final device = _device;
    if (_connected && device != null) {
      unawaited(_send('N').whenComplete(() async {
        try { await device.disconnect(); } catch (_) {}
      }));
    }
    _scanSub?.cancel();
    _connectionSub?.cancel();
    _notifySub?.cancel();
    super.dispose();
  }

  @override
  void didChangeAppLifecycleState(AppLifecycleState state) {
    _foreground = state == AppLifecycleState.resumed;
    if (!_foreground && _connected) unawaited(_neutral(reason: 'App backgrounded: $state'));
    if (_foreground && _connected) _probe();
  }

  Future<void> _requestPermissions() async {
    if (Platform.isAndroid) {
      await [
        Permission.bluetoothScan,
        Permission.bluetoothConnect,
      ].request();
    }
  }

  Future<void> _connect() async {
    if (_connecting || _connected) return;

    setState(() {
      _connecting = true;
      _status = 'Checking Bluetooth…';
    });

    try {
      await _requestPermissions();

      if (!await FlutterBluePlus.isSupported) {
        throw Exception('Bluetooth LE is not supported on this phone.');
      }

      await FlutterBluePlus.adapterState
          .where((state) => state == BluetoothAdapterState.on)
          .first
          .timeout(
            const Duration(seconds: 10),
            onTimeout: () => throw Exception('Turn Bluetooth on and try again.'),
          );

      setState(() => _status = 'Scanning for $sharkDeviceName…');

      final completer = Completer<BluetoothDevice>();

      await _scanSub?.cancel();
      _scanSub = FlutterBluePlus.onScanResults.listen(
        (results) {
          for (final result in results) {
            final advertisedName = result.advertisementData.advName;
            final platformName = result.device.platformName;

            if (advertisedName == sharkDeviceName ||
                platformName == sharkDeviceName) {
              if (!completer.isCompleted) {
                completer.complete(result.device);
              }
              break;
            }
          }
        },
        onError: (Object error) {
          if (!completer.isCompleted) {
            completer.completeError(error);
          }
        },
      );

      await FlutterBluePlus.startScan(
        withNames: const [sharkDeviceName],
        timeout: const Duration(seconds: 8),
      );

      final device = await completer.future.timeout(
        const Duration(seconds: 9),
        onTimeout: () =>
            throw Exception('SharkChair was not found. Make sure the ESP32 is on.'),
      );

      await FlutterBluePlus.stopScan();
      await _scanSub?.cancel();
      _scanSub = null;

      setState(() => _status = 'Connecting…');

      _device = device;

      await device.connect(license: License.nonprofit);
      if (Platform.isAndroid) {
        // The ESP32 displays the pairing passkey in the USB monitor.
        await device.createBond();
      }

      await _connectionSub?.cancel();
      _connectionSub = device.connectionState.listen((state) {
        if (!mounted || !identical(device, _device)) return;

        if (state == BluetoothConnectionState.disconnected) {
          _log('BLE link disconnected (Android connection-state event)');
          _modeEpoch++;
          _invalidate();
          _rxCharacteristic = null;
          _txCharacteristic = null;
          setState(() {
            _connected = false;
            _current = false;
            _pendingProtection = null;
            _mode = null;
            _pendingMode = null;
            _pendingSpeed = null;
            _remote = '';
            _lastReport = null;
            _status = 'Disconnected';
          });
        }
      });

      setState(() => _status = 'Discovering SharkChair service…');

      final services = await device.discoverServices();

      BluetoothCharacteristic? rx;
      BluetoothCharacteristic? tx;

      for (final service in services) {
        if (service.uuid.toString().toLowerCase() != sharkServiceUuid) {
          continue;
        }

        for (final characteristic in service.characteristics) {
          final uuid = characteristic.uuid.toString().toLowerCase();

          if (uuid == sharkRxUuid) {
            rx = characteristic;
          } else if (uuid == sharkTxUuid) {
            tx = characteristic;
          }
        }
      }

      if (rx == null || tx == null) {
        throw Exception(
          'Connected, but the SharkChair BLE characteristics were not found.',
        );
      }

      _rxCharacteristic = rx;
      _txCharacteristic = tx;

      await _notifySub?.cancel();
      _notifySub = tx.onValueReceived.listen((value) {
        final text = utf8.decode(value, allowMalformed: true).trim();
        if (!mounted || !identical(_txCharacteristic, tx) || text.isEmpty) return;

        _report(text);
      });

      await tx.setNotifyValue(true);

      setState(() {
        _connected = true;
        _status = 'Connected';
        _nextProbe = _clock.elapsedMilliseconds + 1500;
        _current = false;
        _pendingProtection = null;
        _mode = null;
        _pendingMode = null;
        _pendingSpeed = null;
        _modeEpoch++;
        _remote = '';
        _lastReport = null;
        _level = 1;
        _battery = null;
      });
      _log('BLE connected; status subscription established');
      await _send('Z');
    } catch (e) {
      try {
        await FlutterBluePlus.stopScan();
      } catch (_) {}

      try {
        await _device?.disconnect();
      } catch (_) {}

      _device = null;
      _invalidate();
      _rxCharacteristic = null;
      _txCharacteristic = null;

      if (mounted) {
        setState(() {
          _connected = false;
          _current = false;
          _status = 'Connection failed: $e';
        });
      }
    } finally {
      if (mounted) {
        setState(() => _connecting = false);
      }
    }
  }

  Future<void> _disconnect() async {
    _log('Operator requested BLE disconnect');
    await _neutral(reason: 'Disconnect button');

    try {
      await _device?.disconnect();
    } catch (_) {}

    if (!mounted) return;

    setState(() {
      _connected = false;
      _current = false;
      _pendingProtection = null;
      _mode = null;
      _pendingMode = null;
      _pendingSpeed = null;
      _modeEpoch++;
      _invalidate();
      _status = 'Disconnected';
      _remote = '';
      _lastReport = null;
    });
  }

  void _report(String text) {
    _lastPacket = text;
    final report = ControlReport.tryParse(text);
    if (report == null) {
      _invalidReports++;
      if (_invalidReports <= 3 || _invalidReports % 20 == 0) {
        _log('Rejected status packet: $text');
      }
      if (_lastReport == null && !text.startsWith('!')) {
        setState(() => _status = 'Waiting for matching ESP32 firmware');
      }
      return;
    }
    _validReports++;
    final mode = report.mode;
    final level = report.level;
    final fuel = report.fuel;
    final protection = report.protection;
    final state = report.state;
    final modeChanged = _mode != null && mode != _mode;
    final modeConfirmed = _pendingMode == mode;
    if (!_current) _log('Valid controller feedback restored');
    if (modeChanged || modeConfirmed || _remote != state) {
      _log('ESP32 mode=$mode state=$state level=$level');
    }
    if (modeChanged) {
      _modeEpoch++;
      _invalidate();
      _pendingSpeed = null;
    }
    if (_moving && (mode != 'A' ||
        !['READY','JOYSTICK','SLOWING','CHECKING CENTER'].contains(state))) {
      // Keep the finger captured until lifted; a new status cannot restart motion.
      _motionGen++;
      _moving = false;
      _awaitLift = true;
      _stick = Offset.zero;
    }
    setState(() {
      _lastReport = DateTime.now();
      _reportTick = _clock.elapsedMilliseconds;
      _current = true;
      _status = 'Connected';
      _remote = state;
      _mode = mode;
      _protectionEnabled = protection;
      if (_pendingProtection == protection) _pendingProtection = null;
      if (modeConfirmed) _pendingMode = null;
      if (_pendingSpeed == level) {
        _log('Speed $level confirmed');
        _pendingSpeed = null;
      }
      _level = level;
      _battery = fuel == 19 ? null : fuel;
    });
    // The mode switch cancels all touches. A fresh neutral acknowledges APP mode;
    // no movement command is generated, even if an old touch was still held.
    if (mode == 'A' && (modeConfirmed || modeChanged)) {
      unawaited(_send('N', appReleaseEpoch: _modeEpoch));
    }
  }

  Future<void> _send(String payload, {int? motion, int? appReleaseEpoch, int? speedEpoch}) {
    final rx = _rxCharacteristic;
    _writes = _writes.then((_) async {
      if (!_connected || rx == null || !identical(rx, _rxCharacteristic)) return;
      if (motion != null && motion != _motionGen) return;
      // Only the automatic APP-release N is scoped. Explicit STOP, lifecycle
      // neutral and watchdog neutral are never suppressed by a mode change.
      if (appReleaseEpoch != null && !allowAppRelease(
          appReleaseEpoch, _modeEpoch, _mode, _pendingMode, _current)) {
        _log('Discarded stale automatic APP release');
        return;
      }
      if (speedEpoch != null && (speedEpoch != _modeEpoch || !_current ||
          _pendingMode != null || _pendingSpeed?.toString() != payload)) return;
      try {
        // Axis bytes can be above 127. These are raw octets, not UTF-8 text.
        await rx.write(payload.codeUnits, withoutResponse: false);
      } catch (e) {
        if (!identical(rx, _rxCharacteristic)) return;
        _log('BLE write failed for ${payload.length == 3 ? "axis packet" : payload}: $e');
        _invalidate();
        if (mounted) setState(() {
          _current = false;
          _pendingMode = null;
          _pendingSpeed = null;
          _status = 'Bluetooth write failed';
        });
      }
    });
    return _writes;
  }

  void _invalidate() {
    _motionGen++;
    _pointer = null;
    _stick = Offset.zero;
    _moving = false;
    _awaitLift = false;
  }

  Future<void> _neutral({String reason = 'Stop/release'}) {
    _log('N requested: $reason');
    _invalidate();
    if (mounted) setState(() {});
    return _send('N');
  }

  String _axes(String kind) {
    final radius = _stick.distance;
    final direction = radius < .13 ? Offset.zero : _stick / radius;
    return String.fromCharCodes([
      kind.codeUnitAt(0), 100 + (direction.dx * 100).round(),
      100 - (direction.dy * 100).round(),
    ]);
  }

  void _probe() {
    if (_probePending || !_connected) return;
    _probePending = true;
    unawaited(_send('Z').whenComplete(() => _probePending = false));
  }

  void _refresh() {
    if (!_connected || !_foreground) return;
    if (_pendingProtection != null && _clock.elapsedMilliseconds - _protectionRequestedAt > 1500) {
      setState(() => _pendingProtection = null);
      if (_current) {
        ScaffoldMessenger.of(context).showSnackBar(
          const SnackBar(content: Text('Change unconfirmed. Check the switch and retry when stopped.')),
        );
      }
    }
    final now = _clock.elapsedMilliseconds;
    if (_pendingSpeed != null && now - _speedRequestedAt > 1500) {
      _log('Speed $_pendingSpeed not confirmed; ESP32 still reports $_level');
      setState(() => _pendingSpeed = null);
    }
    if (_pendingMode != null && now - _modeRequestedAt > 2000) {
      _log('Mode acknowledgement timeout: requested $_pendingMode, last mode $_mode');
      setState(() {
        _pendingMode = null;
        _pendingProtection = null;
        _pendingSpeed = null;
        _mode = null;
        _current = false;
        _status = 'Mode change unconfirmed (BLE link still up)';
      });
      _nextProbe = now;
      unawaited(_neutral(reason: 'Mode confirmation watchdog'));
      return;
    }
    if (_current && now - _reportTick > 1000) {
      _log('BLE report watchdog: ${now - _reportTick} ms since valid report');
      setState(() {
        _current = false;
        _pendingMode = null;
        _pendingProtection = null;
        _pendingSpeed = null;
        _status = 'Controller feedback lost (BLE link still up)';
      });
      _nextProbe = now;
      unawaited(_neutral(reason: 'BLE feedback watchdog'));
      return;
    }
    if (!_current) {
      if (now >= _nextProbe) {
        _nextProbe = now + 1500;
        if (_lastReport == null && _status == 'Connected') {
          setState(() => _status = 'Waiting for matching ESP32 firmware');
        }
        _probe();
      }
      return;
    }
    // Read-only status refresh during a mode handoff. No mode retransmission,
    // no extra neutral, and no wait for marker detection on the phone.
    if (_pendingMode != null && now >= _nextModeProbe) {
      _nextModeProbe = now + 500;
      _probe();
    }
    if (_moving && _mode == 'A' && _pendingMode == null && !_axisPending) {
      _axisPending = true;
      unawaited(_send(_axes('U'), motion: _motionGen).whenComplete(() => _axisPending = false));
    }

  }

  void _drag(PointerEvent event, double size, {bool down = false}) {
    if (_mode != 'A' || _pendingMode != null || _pendingProtection != null) return;
    final travel = size * .32;
    var position = (event.localPosition - Offset(size/2, size/2)) / travel;
    if (down) {
      if (!_foreground || !_current || _remote != 'READY' || _pointer != null || position.distance > .55) return;
      _pointer = event.pointer;
      _awaitLift = false;
      setState(() {});
      return;
    }
    if (_pointer != event.pointer || _awaitLift || !_current) return;
    if (!(Offset.zero & Size.square(size)).contains(event.localPosition)) {
      unawaited(_neutral());
      return;
    }
    if (position.distance < .13) {
      if (_moving) {
        _motionGen++;
        _moving = false;
        // A return to center ends this stroke; a fresh touch starts the next one.
        _awaitLift = true;
        unawaited(_send('N'));
      }
      position = Offset.zero;
    } else {
      // Direction only: any drag outside the dead zone sends the same magnitude.
      position /= position.distance;
    }
    setState(() => _stick = position);
    if (!_moving && !_awaitLift && position != Offset.zero && _remote == 'READY') {
      _moving = true;
      unawaited(_send(_axes('J'), motion: ++_motionGen));
    }
  }

  void _lift(PointerEvent event) {
    if (_pointer == event.pointer) unawaited(_neutral());
  }

  void _power() {
    if (!_current) return;
    if (_remote == 'IDLE') {
      unawaited(_send('A'));
    } else {
      _invalidate();
      setState(() {});
      unawaited(_send('D'));
    }
  }

  bool get _speedEnabled => _current && _pendingMode == null &&
      _pendingSpeed == null && _pointer == null &&
      stationarySpeedAllowed(_mode, _remote);

  void _speed(int step) {
    if (!_speedEnabled) return;
    final level = (_level + step).clamp(1, 5).toInt();
    if (level == _level) return;
    setState(() {
      _pendingSpeed = level;
      _speedRequestedAt = _clock.elapsedMilliseconds;
    });
    _log('Request speed $level in mode $_mode');
    unawaited(_send(level.toString(), speedEpoch: _modeEpoch));
  }

  void _setProtection(bool enabled) {
    if (!_current || _pendingProtection != null) return;
    setState(() {
      _pendingProtection = enabled;
      _protectionRequestedAt = _clock.elapsedMilliseconds;
    });
    unawaited(_send(enabled ? 'SENSORS ON' : 'SENSORS OFF'));
  }

  void _selectMode(String mode) {
    if (!_current || _pendingMode != null || mode == _mode) return;
    _invalidate();
    _modeEpoch++;
    _log('Request mode $mode');
    setState(() {
      _pendingSpeed = null;
      _pendingMode = mode;
      _modeRequestedAt = _clock.elapsedMilliseconds;
      _nextModeProbe = _modeRequestedAt + 350;
    });
    unawaited(_send(mode == 'A' ? 'MODE APP' : (mode == 'J' ? 'MODE JOY' : 'MODE CAMERA')));
  }

  String get _readout {
    if (!_connected || !_current) return _status;
    if (_pendingMode != null) return 'Switching control mode…';
    if (_pendingSpeed != null) return 'Requesting speed $_pendingSpeed…';
    const names = {
      'IDLE': 'Standby',
      'CAMERA WAIT': 'Camera tracking · waiting for Pi',
      'CAM PAUSED': 'Tracking paused · select Phone, then Camera to restart',
      'TARGET LOST': 'Target lost · waiting to reacquire',
      'CAM READY': 'Target detected · following distance reached',
      'FOLLOWING': 'Following marker',
      'READY': 'Ready',
      'JOYSTICK': 'Driving request',
      'ONBOARD JOY': 'Onboard joystick active',
      'JOY READY': 'Onboard joystick ready',
      'CENTER JOYSTICK': 'Center onboard joystick',
      'JOY CAL NEEDED': 'Joystick needs calibration',
      'SLOWING': 'Obstacle nearby · slowing',
      'STARTING': 'Starting',
      'POWERING OFF': 'Powering off',
      'RELEASE TO REARM': 'Release · tap Stop to rearm',
      'RELEASE CONTROL': 'Release control before restarting',
      'TEMP DRIVE MOD': 'Controller requests neutral',
      'FAULT': 'Controller fault',
      'WAIT STATUS': 'Waiting for controller',
      'DRIVE INHIBITED': 'Drive inhibited',
      'OFF UNCONFIRMED': 'Shutdown unconfirmed',
      'CENTERING': 'Centering',
      'CHECKING CENTER': 'Checking center',
      'RESTRICTED': 'Restricted',
    };
    return names[_remote] ?? _remote;
  }

  @override
  Widget build(BuildContext context) {
    final speedEnabled = _speedEnabled;
    final powered = _current && _remote != 'IDLE' && _remote != 'FAULT';
    return Scaffold(backgroundColor: const Color(0xff101519), body: SafeArea(
      child: Column(children: [
        Padding(padding: const EdgeInsets.fromLTRB(16,8,10,4), child: Row(children: [
          const Expanded(child: Text(appName, style: TextStyle(fontSize:21,fontWeight:FontWeight.w700))),
          IconButton(tooltip: 'Connection diagnostics', onPressed: _showDiagnostics, icon: const Icon(Icons.info_outline, size: 20)),
          TextButton.icon(onPressed: _connecting ? null : (_connected ? _disconnect : _connect),
            icon: Icon(_connected ? Icons.bluetooth_connected : Icons.bluetooth, size:18),
            label: Text(_connecting ? 'Pairing…' : (_connected ? 'Disconnect' : 'Connect'))),
        ])),
        Padding(padding: const EdgeInsets.symmetric(horizontal:16, vertical:4),
          child: Wrap(spacing:10, runSpacing:4, crossAxisAlignment:WrapCrossAlignment.center, children:[
            const Text('Control:'),
            ChoiceChip(label:const Text('Phone'), selected:_current && _mode=='A',
              onSelected:_current && _pendingMode==null ? (_)=>_selectMode('A'):null),
            ChoiceChip(label:const Text('Onboard joystick'), selected:_current && _mode=='J',
              onSelected:_current && _pendingMode==null ? (_)=>_selectMode('J'):null),
            ChoiceChip(label:const Text('Camera Tracking'), selected:_current && _mode=='C',
              onSelected:_current && _pendingMode==null ? (_)=>_selectMode('C'):null),
          ])),
        SwitchListTile(
          dense: true,
          title: const Text('Ultrasonic protection'),
          subtitle: Text(!_current ? 'Waiting for controller' :
              _pendingProtection != null ? 'Waiting for confirmation…' :
              _protectionEnabled ? 'On · obstacle slowdown and stop' : 'Off · obstacle limits bypassed'),
          value: _current && _protectionEnabled,
          onChanged: _current && _pendingProtection == null && _pendingMode == null &&
              _pointer == null && (!_protectionEnabled || const {
                'IDLE', 'READY', 'JOY READY', 'CAMERA WAIT', 'CAM PAUSED', 'CAM READY', 'TARGET LOST', 'RELEASE CONTROL',
                'DRIVE INHIBITED', 'CENTER JOYSTICK', 'JOY CAL NEEDED',
              }.contains(_remote)) ? _setProtection : null,
        ),
        Expanded(child: LayoutBuilder(builder: (context, bounds) {
          final width = math.min(bounds.maxWidth - 22, math.min(410.0, bounds.maxHeight * .62));
          return Center(child: SizedBox(width:width,height:width * 1.59,child: LayoutBuilder(builder:(context,p) {
            final w = p.maxWidth;
            Widget place(double x,double y,double wid,double h,Widget child) => Positioned(
              left:w*x, top:w*y,width:w*wid,height:w*h,child:child);
            Widget key(String label,VoidCallback? press) => Semantics(button:true,label:label,
              enabled:press!=null, child:TextButton(onPressed:press,child:const SizedBox.expand()));
            final joy = w*.68;
            final phoneDrive = _current && _mode=='A' && _pendingMode==null;
            return Stack(children:[
              Positioned.fill(
                child: Semantics(
                  label: _current && _battery != null
                      ? 'Cart battery gauge: ${(_battery! * 100 / 18).round()} percent'
                      : 'Cart battery gauge unavailable',
                  child: CustomPaint(
                    painter: Faceplate(
                      _current ? _battery : null,
                      powered ? _level : 0,
                      powered,
                      _current && ['FAULT', 'RESTRICTED', 'OFF UNCONFIRMED'].contains(_remote),
                    ),
                  ),
                ),
              ),
              place(.33,.112,.34,.183,key(powered?'Power off':'Power on',_current && _remote!='FAULT' ? _power:null)),
              place(.09,.366,.185,.31,key('Decrease speed',speedEnabled && _level>1 ? ()=>_speed(-1):null)),
              place(.725,.366,.185,.31,key('Increase speed',speedEnabled && _level<5 ? ()=>_speed(1):null)),
              place(.385,.408,.23,.23,Center(child:Text(
                powered ? '$_level' : '—',
                style:const TextStyle(fontSize:32,fontWeight:FontWeight.w700,color:Color(0xffe9d58a))))),
              place(.10,.717,.80,.10,Center(child:Text(_current && powered ? 'SPEED   $_level / 5' : 'SPEED   —',
                style: const TextStyle(color:Color(0xffcad4ce),letterSpacing:2,fontSize:12,fontWeight:FontWeight.w600)))),
              place(.16,.855,.68,.68,Semantics(enabled:phoneDrive,
                label:phoneDrive ? 'Drive joystick. Drag from the center to choose direction. Speed uses the selected level. Release to stop.' : 'Phone joystick disabled.',
                child:Opacity(opacity:phoneDrive ? 1.0 : .30,
                child:Listener(behavior:HitTestBehavior.opaque,onPointerDown:(e)=>_drag(e,joy,down:true),
                  onPointerMove:(e)=>_drag(e,joy),onPointerUp:_lift,onPointerCancel:_lift,
                  child:CustomPaint(painter:StickPainter(_stick, _pointer!=null)))))),
            ]);
          })));
        })),
        Padding(padding:const EdgeInsets.fromLTRB(16,4,16,10),child:Row(children:[
          Expanded(child:Semantics(liveRegion:true,child:Text(_readout,
            style:const TextStyle(fontWeight:FontWeight.w600,fontSize:15)))),
          OutlinedButton.icon(onPressed:_connected ? _neutral:null,icon:const Icon(Icons.stop,size:18),
            label:const Text('Stop'),style:OutlinedButton.styleFrom(foregroundColor:const Color(0xffffafa4))),
        ])),
      ]),
    ));
  }
}

class Faceplate extends CustomPainter {
  const Faceplate(this.fuel,this.speed,this.power,this.fault);
  final int? fuel;
  final int speed;
  final bool power,fault;

  @override
  void paint(Canvas canvas, Size size) {
    // The faceplate uses a 400-unit design grid, scaled to the available width.
    final c=canvas;
    c.scale(size.width/400);
    final brush=Paint()..isAntiAlias=true;
    const dark = Color(0xff282a30), low = Color(0xff525457), ivory=Color(0xffe9e9dd);
    void fill(Path p,Color color){brush..style=PaintingStyle.fill..color=color;c.drawPath(p,brush);}
    void edge(Path p,Color color,double width){brush..style=PaintingStyle.stroke..strokeWidth=width..color=color;c.drawPath(p,brush);brush.style=PaintingStyle.fill;}
    Path oval(Rect r)=>Path()..addOval(r);
    final body=Path()..moveTo(200,3)..cubicTo(112,3,76,52,54,133)
      ..cubicTo(28,226,10,352,10,521)..cubicTo(10,595,35,625,88,629)
      ..quadraticBezierTo(200,640,312,629)..cubicTo(365,625,390,595,390,521)
      ..cubicTo(390,352,372,226,346,133)..cubicTo(324,52,288,3,200,3)..close();
    c.drawShadow(body,Colors.black,7,false);fill(body,dark);edge(body,const Color(0xff41434a),2);
    void keywell(Path p,Color surface){fill(p,surface);edge(p,const Color(0xff15161a),4);edge(p,const Color(0xff42444a),1);}
    keywell(oval(const Rect.fromLTWH(142,47,116,69)),const Color(0xff232429));
    final powerInk=power ? const Color(0xff90e5a6) : const Color(0xff77a888);
    brush..style=PaintingStyle.stroke..strokeCap=StrokeCap.round..strokeWidth=5..color=powerInk;
    c.drawArc(const Rect.fromLTWH(181,65,38,38),-math.pi/2+.53,2*math.pi-1.06,false,brush);
    c.drawLine(const Offset(200,60),const Offset(200,82),brush);
    brush.style=PaintingStyle.fill;
    void lamps(Offset ctr,double radius,int count,double start,double sweep,int active,bool battery){
      for(int i=0;i<count;i++){
        final a=(start+sweep*i/(count-1))*math.pi/180;
        c.save();c.translate(ctr.dx+radius*math.cos(a),ctr.dy+radius*math.sin(a));
        c.rotate(a+math.pi/2);
        brush.color=i<active ? (battery ? (i<2?const Color(0xfff08068):i<4?const Color(0xffe8bb64):const Color(0xff9adea2)):const Color(0xffe9d58a)) : low;
        c.drawRRect(RRect.fromRectAndRadius(const Rect.fromLTWH(-3,-5,6,10),const Radius.circular(1.4)),brush);c.restore();
      }
    }
    lamps(const Offset(200,111),89,8,217,106,fuel==null?0:(fuel!*8/18).round(),true);
    void battery(double x,bool full){
      final r=Rect.fromLTWH(x,91,18,10);
      brush..color=ivory..style=(full ? PaintingStyle.fill : PaintingStyle.stroke)..strokeWidth=1.8;
      c.drawRect(r,brush);brush.style=PaintingStyle.fill;c.drawRect(Rect.fromLTWH(x+5,88,7,3),brush);
    }
    battery(97,false);battery(285,true);
    final left=Path()..moveTo(84,144)..quadraticBezierTo(39,148,39,220)
      ..quadraticBezierTo(39,260,64,277)..quadraticBezierTo(77,287,94,264)
      ..lineTo(109,246)..quadraticBezierTo(91,212,110,175)..close();
    keywell(left,const Color(0xff25262c));c.save();c.translate(400,0);c.scale(-1,1);
    keywell(left,const Color(0xff25262c));c.restore();
    lamps(const Offset(200,209),61,15,137,266,(speed*15/5).round(),false);
    keywell(oval(const Rect.fromLTWH(159,168,82,82)),const Color(0xff222328));
    // Turtle (left), hare (right).
    fill(Path()..moveTo(47,213)..quadraticBezierTo(56,191,74,207)..lineTo(84,204)
      ..quadraticBezierTo(91,206,86,211)..lineTo(78,213)..lineTo(80,218)
      ..lineTo(73,218)..lineTo(70,215)..lineTo(58,216)..lineTo(56,219)..lineTo(50,219)
      ..lineTo(51,214)..close(),ivory);
    fill(Path()..moveTo(308,211)..quadraticBezierTo(313,198,328,205)
      ..lineTo(334,201)..lineTo(334,189)..quadraticBezierTo(338,187,339,198)
      ..quadraticBezierTo(343,186,345,190)..lineTo(342,203)
      ..quadraticBezierTo(352,210,338,212)..lineTo(330,217)..lineTo(335,221)
      ..lineTo(324,221)..lineTo(320,218)..lineTo(310,219)..lineTo(307,216)
      ..quadraticBezierTo(300,215,305,210)..close(),ivory);
    final divider=Path()..moveTo(83,329)..quadraticBezierTo(200,345,317,329);
    edge(divider,const Color(0xff44464b),1);
    if(fault){
      final tp=TextPainter(text:TextSpan(text:String.fromCharCode(Icons.build.codePoint),
        style:TextStyle(fontSize:17,fontFamily:Icons.build.fontFamily,color:const Color(0xffffb285))),textDirection:TextDirection.ltr)..layout();
      tp.paint(c,const Offset(302,299));
    }
  }
  @override
  bool shouldRepaint(Faceplate o)=>fuel!=o.fuel||speed!=o.speed||power!=o.power||fault!=o.fault;
}

class StickPainter extends CustomPainter {
  const StickPainter(this.offset,this.touched);
  final Offset offset;
  final bool touched;
  @override
  void paint(Canvas c, Size size){
    final r=size.width/2,center=Offset(r,r);
    final p=Paint()..isAntiAlias=true;
    void disc(Offset at,double radius,List<Color> colors,Alignment align){
      p..style=PaintingStyle.fill..shader=RadialGradient(center:align,radius:.94,colors:colors)
        .createShader(Rect.fromCircle(center:at,radius:radius));
      c.drawCircle(at,radius,p);p.shader=null;
    }
    disc(center,r,[const Color(0xff303239),const Color(0xff17181d)],Alignment.topLeft);
    for(final scale in [.91,.78,.65,.52]){
      p..style=PaintingStyle.stroke..strokeWidth=r*.035..color=const Color(0xff151619);
      c.drawCircle(center,r*scale,p);p..strokeWidth=1.2..color=const Color(0xff3b3e43);
      c.drawCircle(center,r*scale-r*.018,p);
    }
    final knob=center+offset*(size.width*.32);
    p..style=PaintingStyle.fill..color=Colors.black54;
    c.drawCircle(knob+Offset(r*.035,r*.065),r*.343,p);
    disc(knob,r*.335,[const Color(0xff5b5e63),const Color(0xff292b30),const Color(0xff17181b)],const Alignment(-.45,-.58));
    p..style=PaintingStyle.stroke..strokeWidth=1.2..color=touched?const Color(0xff87b097):const Color(0xff65676b);
    c.drawCircle(knob,r*.329,p);
  }
  @override
  bool shouldRepaint(StickPainter o)=>o.offset!=offset||o.touched!=touched;
}
