---
name: pr-review
description: Go2_deploy リポジトリの Pull Request をレビューする。PR の差分を仕様書(docs/計画・docs/docker要件定義.md・関連 issue)と突き合わせ、ROS2/colcon・Docker・一般的なバグの観点で指摘をまとめ、Ubuntu 端末なら承認を得て colcon build/test も試す。依存が合わなければ package.xml・Dockerfile を直して全員の環境で通る形を探る。結果はまず会話に出し、ユーザが承認したときだけ PR に投稿する（行に紐づく指摘はインラインコメント）。「PR見て」「#88 レビューして」「このブランチのPRどう？」「マージしていいか確認して」など、PR・ブランチの変更の良し悪しを問われたら、明示的に「レビュー」と言われなくても必ずこの skill を使うこと。
---

# PR レビュー（Go2_deploy）

レビューの目的は、**マージしてよいかの判断材料をユーザに渡すこと**です。
指摘を多く並べることが目的ではありません。仕様とのずれ、壊れる箇所、再現できない手順のように、マージ後に困るものを優先して見つけてください。

研究室の共通基本ルール（`~/.claude/CLAUDE.md`）がこの skill より優先します。特に次の3点に注意してください。

- **PR へのコメントは外部への送信**にあたる（§2）。本文を見せ、ユーザが承認してから投稿する。
- **作業ツリーを切り替えない**。ユーザの未コミットの作業を壊さないよう、ビルドが必要なら worktree を使う（後述）。
- 差分に大きな CSV・運航ログ・`secret`/`confidential`/`生データ` を含む名前のファイルがあれば、**中身は読まず**、そういうファイルが含まれていることだけを指摘する（§1）。

## 1. PR と背景をつかむ

```bash
gh pr view <番号> --json number,title,body,baseRefName,headRefName,author,files,commits,closingIssuesReferences
gh pr diff <番号>
```

- 番号が指定されなければ `gh pr view`（現在のブランチの PR）を使う。それでも見つからなければユーザに聞く。
- 関連 issue（`Closes #N`、本文中の `#N`、コミットメッセージ中の `#N`）は `gh issue view N --comments` で読む。「何をするはずの変更か」の一次情報はここにある。
- base が main 以外の場合（積み上げ PR）、base との差分だけがレビュー対象になる。そのことをレビュー結果の冒頭に書く。

## 2. 仕様と突き合わせる

差分が触れている領域から、対応する仕様書を探して読みます。

| 変更の場所 | まず見る仕様書 |
|---|---|
| `ros2_ws/src/go2_localization` など自己位置推定 | `docs/計画/自己位置推定.md`、`docs/解説/自己位置推定のしくみ.md` |
| `go2_path_planning` / `straight_line_planner` | `docs/計画/経路生成.md`、`docs/解説/経路生成のしくみ.md` |
| `go2_path_following` / `cmd_vel_safety` | `docs/計画/経路追従.md`、`docs/解説/経路追従のしくみ.md` |
| `d1_arm_demo`・アーム関連 | `docs/計画/アーム動作.md`、`docs/解説/D1アームのGazebo統合のしくみ.md` |
| `docker/` | `docs/docker要件定義.md`、`docker/README.md` |
| 全体の段取り | `docs/作業計画.md`、`docs/開発ガイド.md` |

ほかにもパッケージ内の README と issue の受け入れ条件を見てください。表に当てはまらなければ `docs/` を grep して探します。

**実装と仕様が食い違っていたら、どちらが正しいかを決めつけないでください。**
この研究では実機やシミュレータで試した結果、計画のほうを変えることがよくあります。仕様書が古いだけということも十分ありえます。
食い違いを見つけたら、レビュー結果の「要確認」に短く書き、ユーザに問い合わせてください。

```
仕様との齟齬: docs/計画/経路追従.md §3 は最大速度 0.5 m/s、PR は params.yaml で 0.8 m/s。
→ (a) 実装を 0.5 に戻す (b) 計画書を 0.8 に更新する、のどちらですか？
```

1件あたり2〜3行に収めます。根拠（ファイルと節・行）と選択肢を示せば、ユーザはすぐ答えられます。

## 3. 観点

### ROS2 / colcon
- `package.xml` と `CMakeLists.txt` / `setup.py` の依存が、実際の import・`find_package` と合っているか。新しい launch・config・scripts のインストール指定が漏れていないか（ビルドは通るのに `ros2 launch` で見つからない、という失敗がよく起きる）。
- トピック名・フレーム名・TF の親子・QoS が、出す側と受ける側（他パッケージ、`ros2_ws/launch/`、rviz 設定）で一致しているか。
- パラメータの名前と単位が YAML とコードで合っているか。宣言だけされて使われていない、あるいは使われているのに宣言されていない、という不整合がないか。
- 開発環境は Humble、`docker/sim` は Jazzy で、両方が混在している。片方にしかない API やパッケージを使っていないか（例: Jazzy には `rosidl_generator_dds_idl` がない）。
- `chapter1/` サブモジュールは触らない約束になっている。差分に含まれていたら指摘する。
- ROS パッケージは `ros2_ws/src/` のほかに `docker/driver/` 以下（実機ブリッジ・D1 アーム）にもある。依存やトピックの整合は、両方にまたがって確認する。

### Docker / 環境
- Dockerfile の `COPY` 対象が `.dockerignore`（`Dockerfile.dockerignore` を含む）で除外されていないか。過去に #83 で実際に壊れている。
- driver と sim はビルドコンテキストがリポジトリのルートで、`Dockerfile.dockerignore`（BuildKit）とルートの `.dockerignore`（classic builder）の両方が効く。除外リストの変更は3つのファイルで揃っているか。
- compose のマウント先と、スクリプトが前提にしているパスが一致しているか。ホーム直下（`~/marker_detection` など）にあるリポジトリ外のファイルに依存していないか。
- Ubuntu / Mac / WSL2 のどれか1つでしか動かない変更になっていないか（`docker/README.md` の対応表を参照）。
- 手順書や README の更新漏れがないか。PR 本文の「確認」に書かれた手順を、リポジトリと Docker だけで再現できるか。

### 一般
- ロジックの誤り、境界条件（空の経路、ゴール到達直後、センサ途絶、タイムアウト）、例外の握りつぶし。
- 実機に関わる安全性。速度上限、停止処理、`cmd_vel_safety` を迂回する経路がないか。実機で問題が起きたときの被害が大きいので、重めに見る。
- 認証情報、絶対パス、個人環境に固有の値がコミットされていないか。
- テストや検証の記録があるか。ない場合は、どう確かめればよいかを提案する。
- シェルスクリプトやコマンド例では、失敗が終了コードに出るか（`;` と `&&` の違い、パイプ）、再実行や git worktree の中でも動くか（`.git` を直接パスで書いていないか）を見る。

## 4. ビルドとテスト（Ubuntu のときだけ）

`uname -s` が `Linux` で、`docker image inspect arbeit-ros2:humble` が成功するときだけ提案します。
macOS などそれ以外の環境では実行せず、「静的レビューのみ（ビルド未確認）」とレビュー結果に書きます。

**実行前に、次の内容を1回の確認にまとめてユーザに聞いてください。**

> PR #N をローカルブランチ `pr-review-N` として取得し、`.claude/worktrees/pr-N` に取り出します（`.claude/worktrees/` を `.git/info/exclude` に1行足し、git の管理対象から外します。コミットはされません）。Docker（arbeit-ros2:humble）内で変更パッケージ `<pkg...>` を colcon build/test します。所要時間は数分の見込みです。worktree とブランチ `pr-review-N` は、この PR がマージまたはクローズされるまで残します（消すときは改めて確認します）。実行してよいですか？

承認されたら、次を実行します。

```bash
git fetch origin +pull/<N>/head:pr-review-<N>   # + : 前回のブランチが残っていて PR が force-push されていても上書きできる
exclude="$(git rev-parse --git-path info/exclude)"   # worktree の中では .git がファイルなので、パスを直接書かない
grep -qx '.claude/worktrees/' "$exclude" || echo '.claude/worktrees/' >> "$exclude"
git worktree add .claude/worktrees/pr-<N> pr-review-<N>
docker run --rm -v "$PWD/.claude/worktrees/pr-<N>/ros2_ws:/home/ros/ros2_ws" arbeit-ros2:humble \
  zsh -ic 'cd ~/ros2_ws && colcon build --symlink-install --packages-up-to <pkg...> && colcon test --packages-select <pkg...> && colcon test-result --verbose'
```

- `&&` でつなぐのは、ビルドの失敗を終了コードに出すため。`colcon test` はテストが落ちても 0 を返すので、テストの失敗は `test-result` の出力で読む。
- **ビルド対象のパッケージは、差分に含まれるファイルの上位にある `package.xml` で判定する**（ディレクトリ名では決めない）。場所によって扱いが変わる。
  - `ros2_ws/src/` 以下：この手順でビルドする。
  - `docker/driver/` 以下（`bridge`・`d1_bridge/*` など）：driver イメージ（`docker/driver/Dockerfile`、`go2-driver:humble`）でのビルドが必要なので、この手順の対象外。「driver 側は未ビルド」とレビュー結果に明記する。
  - そのほかの場所：同じように扱いを判断し、未ビルドならそう書く。
- 対象パッケージが1つもない場合（`ros2_ws/launch/`・rviz 設定・ドキュメントだけの変更など）はビルドしない。Dockerfile が変わっていれば、イメージのビルドを別途提案する。

### 依存が合わないとき：環境を揃える方向で直す

Docker を使っているのは、全員の環境を揃えるためです。
「自分の端末に足したら通った」で終わらせると、次の人の環境で同じように壊れます。
依存が合わずにビルドやテストが失敗したら、**リポジトリにある定義（`package.xml`・Dockerfile）を直せば、誰の環境でも通る**状態を目指してください。

1. **原因を切り分ける**。次のどれにあたるかを見る。
   - PR が `package.xml` に依存を書き忘れている → `package.xml` に足す。
   - 依存は宣言されているのに、イメージに入っていない → Dockerfile の `rosdep` / `apt` の行に足す。
   - PR が Dockerfile を変えているのに、手元のイメージが古い → PR の Dockerfile でイメージを作り直せば解決する。
   - Humble と Jazzy の差など、パッケージ自体が存在しない → 代わりのパッケージか、実装の変更を提案する。
2. **直し方を確かめる**。直した定義で本当に通るかを、使い捨ての環境で試す。
   - worktree の中で `package.xml` / Dockerfile を直し、`docker build -t arbeit-ros2:pr-<N> <worktree>/docker` でレビュー用の別タグのイメージを作ってビルドし直す。共有の `arbeit-ros2:humble` タグは上書きしない。
   - `docker run --rm` のコンテナ内で `rosdep install` を試すだけなら、ホストにもイメージにも残らない。ただし、どちらの方法でもインストールを伴う。**何を・なぜ入れるかを説明し、承認を得てから実行する**（共通ルール§3）。
   - ホストへの `apt install` はしない。
3. **指摘にまとめる**。通った差分（`package.xml` / Dockerfile の具体的な変更行）を「要修正」に書き、インラインコメントの提案（`suggestion`）として出す。worktree での修正は確かめるためだけのもので、PR ブランチへのコミットや push はしない（ユーザが頼んだ小さな文書修正だけは例外で、確認のうえ通常の push で積んでよい。force push はしない。`CLAUDE.md` の運用方針を参照）。

- `docker/sim`（Jazzy）側のイメージ再ビルドは時間がかかる。上の手順に入る前に、所要時間の見込みを添えて確認する。
- 2 の手順はインストールを伴うので、最初の確認とは別に承認を取る。そのとき、作った `arbeit-ros2:pr-<N>` イメージを最後に `docker image rm` で消すことも伝える。

### 後片付け

レビュー用の worktree `.claude/worktrees/pr-<N>` とブランチ `pr-review-<N>` は、**レビューを返した直後には消さない**。再レビューや指摘の確認に使うため、その PR がマージまたはクローズされるまで残す。

マージまたはクローズされたら、消してよいかをユーザに確認し、承認されたら `git worktree remove --force .claude/worktrees/pr-<N>` と `git branch -D pr-review-<N>` を実行する。

レビュー用に作ったイメージ（`arbeit-ros2:pr-<N>` など）は残さず、確認が済んだらすぐ `docker image rm` で消す。

## 5. レビュー結果

次の形で会話に出します。指摘がない区分は丸ごと省いてください。

```markdown
## PR #N レビュー: <タイトル>

**結論**: マージ可 / 修正後マージ可 / 要相談（1〜2文で理由も）
**確認範囲**: 静的レビュー＋colcon build/test（<pkg>: 成功/失敗） または 静的レビューのみ（ビルド未確認）

### 要確認（ユーザへの質問）
- 仕様との齟齬など、判断をもらいたいこと

### 要修正
- `path/to/file.py:42` — 何が問題か。どういう条件で壊れるか。直し方の案。

### 提案
- 直さなくてもマージできるが、直すとよいこと

### 良かった点
- あれば1〜2点（なくてよい）
```

- 指摘には必ず `ファイル:行` と「どういう条件で何が起きるか」を付ける。推測にとどまる指摘はそう書く（共通ルール§6）。
- 好みの問題（命名の好き嫌いなど）は書かない。

## 6. PR へのコメント（承認制）

レビュー結果を出したあとに、「PR に投稿しますか？」と聞きます。
承認されたときだけ投稿します。

**この確認メッセージの先頭に、「この PR は何か」の要約を付けます。** レビュー結果（§5）の中には書きません。
ユーザは投稿の可否を決める時点で、何の PR にコメントするのかを即座に思い出せる必要があるためです。
- 3〜5行以内。PR 本文や差分の言葉をそのまま写さず、平易に言い直す。
- 変更後の挙動を具体的に書く（例:「サービスを呼ぶとブリッジが送信を止める」）。ファイル名の羅列で済ませない。
- 影響範囲（実機に影響するか、既定の動きは変わるか）を1行入れる。

```
PR #N「<タイトル>」にこのレビューを投稿していいですか？

この PR は何か:
- 何を: ...
- なぜ: ...（関連 issue）
- 影響: ...

投稿するもの: 本文（結論・インライン一覧）＋インライン <件数> 件（<ファイル:行 の一覧>）
```

この要約は会話用で、PR に投稿する本文には含めません。

### 本文とインラインの振り分け

読む人が該当箇所の横で読めるほうが早く伝わるものは、インラインコメントにします。

| インラインにする | 本文（全体コメント）にする |
|---|---|
| 特定の行についての「要修正」「提案」 | 結論・確認範囲・ビルド結果 |
| そのまま適用できる修正案（` ```suggestion ` ブロック） | 複数ファイルにまたがる設計上の指摘 |
| 仕様との齟齬のうち、特定の行（パラメータ値など）で起きているもの | 差分に含まれない行についての指摘（漏れているファイルなど） |

本文には結論と、インラインに書いたことの一覧（1行ずつ）を残します。本文だけを読んでも全体がわかるようにするためです。

投稿の前に、どの指摘をインラインにするか（`ファイル:行` の一覧）と本文を見せて承認をもらいます。

### 投稿方法

インラインコメントと本文は、1つのレビューとしてまとめて投稿します。こうすると通知が1回で済みます。

```bash
# <scratchpad>/pr-<N>-review.json
{
  "event": "COMMENT",
  "body": "## PR #N レビュー ...（本文）",
  "comments": [
    {"path": "ros2_ws/src/go2_path_following/config/params.yaml", "line": 12, "side": "RIGHT",
     "body": "計画書 §3 では 0.5 m/s です。どちらに合わせますか？"},
    {"path": "ros2_ws/src/foo/package.xml", "line": 20, "side": "RIGHT",
     "body": "`tf2_geometry_msgs` が抜けていてビルドが失敗します（Docker 内で確認済み）。\n```suggestion\n  <depend>tf2_geometry_msgs</depend>\n```"}
  ]
}

gh api repos/{owner}/{repo}/pulls/<N>/reviews -X POST --input <scratchpad>/pr-<N>-review.json
```

- `line` は **PR 後のファイルの行番号**で、差分の hunk に含まれる行でなければならない（含まれないと 422 エラーになる）。複数行にまたがるときは `start_line` と `line` を指定する。hunk の外を指す指摘は本文に回す。
- `suggestion` ブロックの中身は、指定した行を**丸ごと置き換える**内容にする。インデントもそのまま書く。
- インラインにする指摘がなければ、`gh pr review <N> --comment --body-file <scratchpad>/pr-<N>-review.md` で本文だけを投稿する。
- `event` は既定で `COMMENT` にする。`APPROVE` や `REQUEST_CHANGES` は、ユーザが明示したときだけ使う。
- 「要確認」の質問にユーザがすでに答えていれば、その答えを反映した内容で投稿する。
- 投稿する内容に、機密データの中身や認証情報が含まれていないことを確認する。
