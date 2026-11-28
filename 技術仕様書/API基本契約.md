# API 基本契約案（Phase 1）

公開 HTTP API の設計用メモ。正式な OpenAPI 仕様は後続フェーズで定義する。公式 CLI も他のクライアントと同じ API を利用する。

## 現在の試作API

- `GET /v1/status` は `simulation_seconds`、`state`、`controls`、`environment` を返す。`state.tick` は最後に完了した tick。
- `POST /v1/equipment/{id}/commands` は `Content-Type: application/json` で `{"operation_id":"任意の一意なID","field":"speed","value":0.3}` のように送る。受付時は HTTP 202 と `operation_id`, `apply_tick` を返す。操作は次の tick の開始時に受付順に適用する。設備・項目は README の表を参照。
- 同じ操作 ID と同じ設備・項目・値の再送は HTTP 200 で最初の受付結果を返し、別の内容なら HTTP 409。受付記録はサーバー稼働中だけメモリに保持され、再起動時に消える。現状は履歴の件数制限・永続化がない。
- 拒否時は HTTP エラーと `code`, `message` を返す。サーバーは 127.0.0.1 にのみバインドし、外部公開向け認証・TLS はない。

## 今後の基本契約

- JSON、`/v1`、物理量の単位を明示したフィールド名を使う。各状態応答に tick とシミュレーション時刻を含める。
- `GET /v1/equipment` で設備の ID・種別・状態を列挙し、`GET /v1/equipment/{id}/schema` でポート、操作範囲、単位、応答時間、安全域を返す。`GET /v1/equipment/{id}/state` は設定値と実測値を区別する。
- `POST /v1/equipment/{id}/commands` は操作 ID と目標設定を受け、検証後に tick 境界で適用する。結果に受付状態と適用 tick を返す。同じ操作 ID の再送は二重適用しない。ID の保存期間・異なる内容で再利用した際のエラー・同時受付順序は OpenAPI 実装時に規定する。
- 不正値、未解放、存在しない設備、操作不能などの理由を機械判読可能なコードと説明で返す。内部の在庫や温度を直接書き換える公開操作は設けない。
- 本番と設計試験は別状態。試験は環境の初期値・時刻指定変化、停止操作、シード、期間を指定可能にする。外部自動制御との接続方式、イベント順序、結果取得形式は後続で決定する。
- 本段階の Go の `simulation` パッケージは仮モデルであり、HTTP 契約の完全なデータモデルではない。初期機能には冷却、故障、劣化、保守、圧力などの項目はまだない。

## 経営の試作 API

- `GET /v1/company` は `tick`、`simulation_seconds`、仮契約電力・売電単価・株価、今回と直前の評価期間の供給率、`last_tick`・`total`・`window` の売電量・需要量（kWh）、収益・費用内訳・収支（cr）を返す。`window_ticks` は直近最大60 tick の件数。前回の評価がない場合 `period_supply_rate` は null。
- 契約と経営指標はサーバー起動時に初期化し、メモリ上のみ保持する。計算値と評価規則は [経営試作仕様](../仕様書/経営試作仕様.md) を参照する。
