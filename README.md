# RIOS

設備運用シミュレーションのMVP。仕様は [MVP仕様書](MVP仕様書.md)、モデルの検討案は [設備モデル仕様書](設備モデル仕様書.md) を参照。

起動から設備操作までの手順は [操作ガイド](操作ガイド.md) を参照。

## Go 開発環境

Go 1.27 以降を使用する。この環境には Linux x86-64 用 Go 1.27.4 を `.tools/go` に導入している。このディレクトリは Git の管理対象外で、他の環境には自動的に含まれない。

プロジェクトのルートで次を実行すると、現在のシェルで Go を使える。

```bash
export PATH="$PWD/.tools/go/bin:$PATH"
go version
```

別の環境では [Go公式のインストール手順](https://go.dev/doc/install) に従って Go 1.27 以降をインストールする。既に互換バージョンが PATH にあれば `.tools/go` は不要。

Go のソースを追加した後は、プロジェクトルートで以下を実行する。

```bash
go test ./...
go vet ./...
```

## リアルタイム運転（試作）

プロジェクトのルートで、サーバーを起動する。既定では `127.0.0.1:8080` で待ち受け、1秒ごとに1 tick進む。3設備は下記の高速試験と同じ設定で自動的に運転を開始する。Ctrl+C で終了する。

```bash
go run ./cmd/rios-server
```

別のターミナルで状態を確認し、設備の設定を変更できる（新しいシェルでは上記の PATH 設定も必要）。

```bash
go run ./cmd/rios status
go run ./cmd/rios set pump-01 speed 0.3
go run ./cmd/rios set generator-01 on false
go run ./cmd/rios set generator-01 on true
```

`status` は1秒ごとに更新されるモニターを起動する。`Ctrl+C` でモニターだけを終了できる。モニター表示中の操作は別ターミナルで行う。操作可能な設備と設定は次のとおり。`on` は `true` / `false`、その他は 0〜1 の割合。操作は次の tick から反映され、モニターは目標値と実測値を並べて表示する。停止時は出力が直ちに止まり、実測の操作量は徐々に0へ戻る。

| 設備ID | 設定 |
|---|---|
| `miner-01` | `on`, `speed`, `export` |
| `pump-01` | `on`, `speed`, `valve` |
| `generator-01` | `on`, `load` |

ポート変更は `go run ./cmd/rios-server -port 8081`、CLI接続先変更は `go run ./cmd/rios -server http://127.0.0.1:8081 status`。サーバーはローカル接続専用で、認証やTLSは未実装。設定ファイルは `-config simulation/parameters.json` で指定できる。状態はメモリ上にのみ保持し、終了すると失われる。再起動すると初期状態から始まる。プロセスが遅延した場合、失われたtickをまとめて再実行せず、実時間よりシミュレーションが遅れることがある。

## 高速試験

固定条件で起動から120 tickを実行し、最後の状態を JSON で表示する。

```bash
go run ./cmd/rios-sim -ticks 120
```

`-config simulation/parameters.json` で JSON ファイルから仮パラメータを読み込める。指定しない場合は同じファイルをビルド時に組み込んだ初期値を使用する。水車の30 kWを含め、数値はバランス調整前の仮値。`tick_seconds` は既定で1秒。

本試作は設備の連動、有限在庫、電力配分、操作の応答遅れを確認するもの。冷却、圧力・温度、劣化・故障、保守、接続変更、本格的な設計試験、保存および進行・経営は未実装。`rios-sim` は固定シナリオを動かす開発用ツールで、`rios` は試作 HTTP API を使う CLI。現在の API と将来の方向性は [API基本契約](API基本契約.md) に記載。

モジュール名 `rios` は仮名。公開先が決まった時点で、実際のリポジトリのパスに変更する。
