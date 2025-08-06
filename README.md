# プロンプト
```text
目的：
レゴEV3で製作した文字描画ロボットのXYプロッタ制御における精度と滑らかさの課題を解決する。

プロジェクト概要：
EV3モーター2基でX-Y軸を独立制御し、任意のピクセル座標を回転角に変換してペンを上下動させる構造をシミュレート。600×420ピクセル領域内で画像や文字を描画可能とする。

ユーザー要件：
- 入力画像(test.bmp)を600×420にクリップ・パディングしてグレースケール二値化
- スケルトン抽出(OpenCV ximgproc.thinning or scikit-image skeletonize)
- スケルトン画素から経路を走査して枝分かれ・端点・閉ループを検出
- Ramer-Douglas-Peuckerアルゴリズムで経路を簡略化 (epsパラメータ)
- パスの書き順最適化: 隣接距離＋方向転換角度のコスト最小化
- 微小移動(min_moveパラメータ)を除去してモーター制御負荷を低減
- コマンド列('move',x,y)、ペン上下('down','up')を生成
- main.pyでplan_commands_from_imageを呼び出し、コマンド実行およびシミュレーション
- CV2によるリアルタイム描画: アップスケール、フレーム間隔(display_interval)制御
- VSCode launch.jsonでF5実行時にデバッガーなし起動を設定

これまでの実装内容：
- planner.py:
  • preprocess_image: 画像のクリップ・パディング・二値化
  • skeletonize_image: スケルトン化
  • extract_skeleton_paths: スケルトン画素の経路分割と分岐/端点/閉ループ検出
  • rdp: 経路簡略化(R-D-P)
  • reorder_paths: 距離＋角度差ヒューリスティックで書き順最適化
  • plan_commands_from_image: 一連処理の統合、微小移動フィルタリング
- main.py:
  • run_simulation_with_plot: コマンド列受け取り→EV3シミュレータ更新→リアルタイムCV2表示
  • run_simulation: デバッグなし実行と結果出力(result.png)
- ev3.py:
  • Motor/NoisyMotor: 速度設定・ノイズ付き角度更新
  • PlotterEnvironment: モーター角度取得、コマンド制御、プロット結果管理、ペン位置描画
- .vscode/launch.json:
  • noDebug: true によるmain.pyのシェル実行設定

原課題内容:
目的：レゴEV3で製作した、平面に文字を描くロボットの制御に関する課題解決。
ロボットの概要：X-Y軸の動きを2つのEV3モーターで制御するプロッタ。ピクセル座標→回転角変換済み、ペン上下・移動コマンド受信。
直面している課題：モーター制御でペン先が位置ずれ、特に斜め線でXY協調せずガタつく。
要求される解決策：フィードバック制御（P/PID）、協調制御（距離比率による同時制御）を導入し滑らか描画実現。
物理的考慮事項：構造剛性強化、原点タッチセンサ設定精度向上、ピクセル/回転角の正確測定。
```