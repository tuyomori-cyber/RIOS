# API 基本契約案（Phase 1）

公開 HTTP API の設計用メモ。正式な OpenAPI 仕様は後続フェーズで定義する。公式 CLI も他のクライアントと同じ API を利用する。

## 現在の試作API

- `GET /v1/status` は `simulation_seconds`、`state`、`controls`、`environment` を返す。`state.tick` は最後に完了した tick。
- `POST /v1/equipment/{id}/commands` は `Content-Type: application/json` で `{"operation_id":"任意の一意なID","field":"speed","value":0.3}` のように送る。受付時は HTTP 202 と `operation_id`, `apply_tick` を返す。操作は次の tick の開始時に受付順に適用する。設備・項目は README の表を参照。
- 同じ操作 ID と同じ設備・項目・値の再送は HTTP 200 で最初の受付結果を返し、別の内容なら HTTP 409。受付記録はサーバー稼働中だけメモリに保持され、再起動時に消える。現状は履歴の件数制限・永続化がない。
- 拒否時は HTTP エラーと `code`, `message` を返す。サーバーは 127.0.0.1 にのみバインドし、外部公開向け認証・TLS はない。
- `GET /v1/status` の `state` に設備別の `miner_wear`、`pump_wear`、`generator_wear`（0〜1）、`maintenance` に整備中の設備 ID と `start_tick`・`end_tick` を返す。70%以上は警報、100%で故障。
- `POST /v1/mail/maintenance` に `{"operation_id":"一意なID","equipment_id":"miner-01"}` を送り、停止済み設備への整備を依頼する。受付は HTTP 202、同一 ID・対象の再送は HTTP 200 で元の受付を返す。別対象なら 409。整備中・運転中・対象に未適用操作がある場合は 409。整備中の設備操作と故障設備の起動も 409。同 ID の管理は設備操作とは別。
- `GET /v1/mail` は送信した整備依頼と受信した完了通知の配列を返す。メール・整備・受付記録はメモリ上のみ。整備の境界と仮係数は [整備試作仕様](../仕様書/整備試作仕様.md) を参照。
- `GET /v1/status` の `maintenance_completed` は設備 ID ごとの最新の整備完了メールの受信 tick を返す。次の同設備への依頼時に該当表示を消す。状態モニターは `end_tick - state.tick` を整備予定の残り tick として表示し、完了後は受信メールの要約を表示する。これは作業の実測進捗ではない。

## 今後の基本契約

- JSON、`/v1`、物理量の単位を明示したフィールド名を使う。各状態応答に tick とシミュレーション時刻を含める。
- `GET /v1/equipment` で設備の ID・種別・状態を列挙し、`GET /v1/equipment/{id}/schema` でポート、操作範囲、単位、応答時間、安全域を返す。`GET /v1/equipment/{id}/state` は設定値と実測値を区別する。
- `POST /v1/equipment/{id}/commands` は操作 ID と目標設定を受け、検証後に tick 境界で適用する。結果に受付状態と適用 tick を返す。同じ操作 ID の再送は二重適用しない。ID の保存期間・異なる内容で再利用した際のエラー・同時受付順序は OpenAPI 実装時に規定する。
- 不正値、未解放、存在しない設備、操作不能などの理由を機械判読可能なコードと説明で返す。内部の在庫や温度を直接書き換える公開操作は設けない。
- 本番と設計試験は別状態。試験は環境の初期値・時刻指定変化、停止操作、シード、期間を指定可能にする。外部自動制御との接続方式、イベント順序、結果取得形式は後続で決定する。
- 本段階の Go の `simulation` パッケージは仮モデルであり、HTTP 契約の完全なデータモデルではない。冷却、圧力などの項目はまだない。劣化・故障・整備は仮モデル。

## 経営の試作 API

- `GET /v1/company` は `tick`、`simulation_seconds`、仮契約電力・売電単価・株価、今回と直前の評価期間の供給率、`last_tick`・`total`・`window` の売電量・需要量（kWh）、収益・費用内訳・収支（cr）を返す。`window_ticks` は直近最大60 tick の件数。前回の評価がない場合 `period_supply_rate` は null。
- 契約と経営指標はサーバー起動時に初期化し、メモリ上のみ保持する。計算値と評価規則は [経営試作仕様](../仕様書/経営試作仕様.md) を参照する。
- `/v1/status` の `environment` は最後に完了した tick に適用された需要・水位・採掘可能量を示す（初期状態では時刻 0 の条件）。需要電力量と供給率はその tick の需要に基づく。シナリオの切替はサーバー起動時の引数で指定する。
