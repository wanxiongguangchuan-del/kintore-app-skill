# 筋トレ記録アプリを作るスキル（Claude Code 用）

Claude Code に「筋トレアプリを作って」と頼むだけで、**3D のお手本アニメつきの筋トレ記録アプリ**が自分専用にでき、スマホのホーム画面から使えるようになります。

- 68種目のお手本アニメ（効く筋肉が赤く光る・道具の通り道が光る点線）入り
- 今日の記録（セット・回数・重さ）、前回の記録、種目ごとのメモ、メモタブ
- 記録は自分のスマホの中だけに保存（外に送られない）。オフラインでも動く
- 無料で公開できる（Vercel など）。Blender などの難しい道具は**いりません**

## 入れ方

Claude Code を開いて、次の2行を1行ずつ入れます。

```
/plugin marketplace add wanxiongguangchuan-del/kintore-app-skill
/plugin install kintore-app@kintore-app
```

または、このリポジトリの URL を Claude Code に貼って「このスキルを入れて」と頼んでも入れてくれます。

## 使い方

Claude Code に話しかけるだけです。

- 「筋トレアプリを作って」
- 「自宅でできる種目だけにして」
- 「アプリの名前を〇〇にして」
- 「公開してスマホに入れたい」

公開には無料の Vercel のアカウントを使います（途中で Claude がログインの画面を出します）。

## 中身

| 場所 | 中身 |
|---|---|
| `skills/kintore-app/SKILL.md` | Claude が読む作り方の説明 |
| `skills/kintore-app/app/` | アプリ本体（index.html・お手本アニメ 68種目） |
| `skills/kintore-app/blender/` | お手本アニメの作り方（上級者向け・なくても使えます） |

## 素材について

- お手本アニメの人体は [MakeHuman（MPFB）](https://static.makehumancommunity.org/mpfb.html) で作りました。MakeHuman で作った人体は CC0（自由に使ってよい素材）です。
- アニメは Blender で作りました。
