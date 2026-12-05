# REGULUS02 receiver

Arduino IDEで `REGULUS02_RECEIVER/REGULUS02_RECEIVER.ino` を開きます。Freenove ESP32-WROVERではボードに ESP32 Wrover Module を選び、受信機のCOMポートに書き込みます。Arduino-ESP32の標準ライブラリを使います。

1. 機体にはstruct版の `regulus02_usb_test` を使用します。モーターを動かせる状態になるため、机上試験では車輪を浮かせてください。
2. 地上局で受信機のCOMポートを指定します。PowerShellでは `$env:SERIAL_PORT = 'COM5'` のように設定してから `npm.cmd run dev`。地上局は構造体に対応する `kotaki` を使用します。
3. 受信機のLEDは機体フレームが届くと短く2回ずつ点滅します。機体側も更新すると、受信機からの確認応答が届いた機体でも短く2回ずつ点滅します。ESP-NOWの初期化失敗時は受信機が0.25秒間隔で連続点滅します。USBシリアルは115200 baudでバイナリを送るため、地上局を使う間はArduino IDEのシリアルモニターを閉じます。受信機の診断情報は機体が停止中でも毎秒届きます。

無線はチャネル1を使います。struct版の108バイト（通常）、127バイト（GPS付き）をCRC検証してUSBへ転送します。地上局からの22バイトのコマンドもCRCを検証して機体に送信できます。パケット定義は `Regulus02Protocol.h` にあります。

無線の初期化結果、チャネル、無線受信数、破棄数、シリアルへの転送数、確認応答数は地上局のバックエンドのログで確認できます。
