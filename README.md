# Maya Intersection Marker

A plugin for Autodesk Maya that detects and visualizes mesh intersections in the viewport.
![Sample](https://github.com/yamahigashi/MayaIntersectionMarker/blob/doc/doc/Animation.gif)


## Description

The Maya Intersection Marker is a plugin designed to streamline the process of checking for 
mesh intersections or 'penetrations' in animations. By automatically detecting and visualizing 
these intersections within Maya's viewport, this plugin reduces the time and effort required 
to identify and resolve these issues, ensuring smoother animations and improved efficiency in 
your workflow.

## Features

* Automatic pairwise, 1-to-N multi-mesh, and additive single-mesh self-intersection detection
* Real-time VP2 visualization with X-Ray mode, per-mesh colors/opacity, and exact intersection contour lines
* High-performance persistent Intel Embree 4 dynamic BVH Refit + `rtcCollide`
* Pipeline QA output plugs (`outputIntersected`, `outIntersectedFacesA`, `outIntersectedFacesB`)

## Installation
Follow the steps below to install the Maya Intersection Marker plugin:

1. **Download the ZIP File:** Navigate to the [Releases](https://github.com/yamahigashi/MayaIntersectionMarker/releases) page of this repository and download the latest [ZIP file](https://github.com/yamahigashi/MayaIntersectionMarker/releases/latest/download/MayaIntersectionMarker.zip).

2. **Extract the ZIP File:** Once downloaded, extract the contents of the ZIP file.

3. **Move Files to Maya Modules Folder:** Take the extracted files and move them to the Maya modules folder, typically located at `%USERPROFILE%\Documents\maya\modules`.
<img src="https://raw.githubusercontent.com/yamahigashi/MayaIntersectionMarker/doc/doc/Install3.png" width="660">

Note: `%USERPROFILE%` is an environment variable that corresponds to the current user's home directory. Make sure to check if your Maya modules folder is located in this directory.

Additionally, the Maya modules folder can be any location that has been configured in the `MAYA_MODULE_PATH` environment variable. Ensure that this environment variable is properly set if you wish to use a custom location for your Maya modules.

## Compatibility
- Maya 2027 (Windows / Linux)
- Maya 2026 (Windows / Linux)
- Maya 2025 (Windows / Linux)
- Maya 2024 (Windows / Linux)
- Maya 2023 (Windows / Linux)
- Maya 2022 (Windows / Linux)
- Maya 2020 (Windows / Linux)


## Usage
Using the Maya Intersection Marker plugin is straightforward:

1. **Select Meshes:** Select 1 mesh (self-intersection), 2 meshes (pairwise), or 3+ meshes (1-to-N: first mesh vs. all remaining meshes).

2. **Run the Command:** After selecting the meshes, execute the menu `Window > Intersection Marker`, or run the `intersectionMarker` command in the command line or script editor.
<img src="https://raw.githubusercontent.com/yamahigashi/MayaIntersectionMarker/doc/doc/Menu.png" width="660">

This will visualize any intersections between the selected meshes directly within the viewport.



## Build Instructions

This section is for developers who want to contribute to the project or build it from source. Here's how you can build the Maya Intersection Marker plugin:

### Prerequisites

* **Visual Studio 2022 (x64)**
* **CMake:** Used for build automation. Download from [cmake.org](https://cmake.org/download/).
* **Embree 4.x:** High-performance ray tracing / BVH library. Download from [RenderKit/embree](https://github.com/RenderKit/embree/releases) and extract to `lib/embree`.
* **GLM:** Header-only C++ mathematics library. Download from [g-truc/glm](https://github.com/g-truc/glm/releases) and extract to `lib/glm`.
* **Autodesk Maya Devkit / SDK:** Install Maya or the Devkit for your target version from [Autodesk Platform Services](https://aps.autodesk.com/developer/overview/maya-api).


### Build Steps

1. **Clone the Repository:** Clone this repository to your local machine.
2. **Place Dependencies:** Put Embree 4.x under `lib/embree` and GLM under `lib/glm`.
3. **Configure Target Version:** Edit `MAYA_VERSION` in `build.bat` (or use `buildAll.bat` to build all supported Maya versions and package `modules/MayaIntersectionMarker.zip`).
4. **Run the Build Script:** Execute `build.bat` or `buildAll.bat` to configure with CMake, build in Release mode, and install to `modules/`.

### Running Unit Tests (without Maya SDK)

```sh
cmake -S tests -B build-tests -DCMAKE_BUILD_TYPE=Release -DGLM_DIR=lib/glm
cmake --build build-tests --config Release --parallel
ctest --test-dir build-tests -C Release --output-on-failure
```

### Troubleshooting

If you encounter any issues while building the project, please open an issue in this repository or refer to the CMake or Embree documentation.

### Additional Notes

Make sure that your system's environment variables are set up correctly for both CMake and Embree. Proper paths should be included in your system's PATH variable.


## Changelog
See [CHANGELOG.md](CHANGELOG.md).

## License
MIT

## Contributing

This project is in its early stages, and we warmly welcome any feedback or contributions. Pull requests are welcome. For major changes, please open an issue first to discuss what you would like to change. Ensure the tests pass before you make a request.

## Contact

yamahigashi - [anamorphobia@𝕏Twitter](https://twitter.com/anamorphobia)

Project Link: [https://github.com/yamahigashi/MayaIntersectionMarker](https://github.com/yamahigashi/MayaIntersectionMarker)


---

## 概要
Maya Intersection Markerは、アニメーション中のメッシュの交差や「貫通」をチェックする
プラグインです。Mayaのビューポート内でメッシュどうしの交差をリアルタイムに検出し、可視化
することが可能です。目視によるチェックの労力を削減し、ワークフローの効率向上を実現します。

## 特徴
- ペアワイズ・1 対 N マルチメッシュ・加算型自己交差の自動検出
- VP2 ビューポートでのリアルタイム可視化（X-Ray 透視、メッシュ別色・透過度、厳密交差ライン表示）
- 永続 Intel Embree 4 動的 BVH Refit + `rtcCollide` による高速処理
- パイプライン QA 向け出力プラグ（`outputIntersected`, `outIntersectedFacesA`, `outIntersectedFacesB`）


## インストール
Maya Intersection Markerプラグインをインストールする手順は以下の通りです：

1. ZIPファイルの **ダウンロード**: このリポジトリの [Releases](https://github.com/yamahigashi/MayaIntersectionMarker/releases) ページに移動し、最新の [ZIP file](https://github.com/yamahigashi/MayaIntersectionMarker/releases/latest/download/MayaIntersectionMarker.zip) をダウンロードします。
2. ZIPファイルの**展開**: ダウンロードしたZIPファイルの内容を展開します。
3. Maya**モジュールフォルダへの移動**: 展開したファイルを*Mayaのモジュールフォルダ*に移動します。通常、このフォルダは `%USERPROFILE%\Documents\maya\modules` (マイドキュメントのなかの maya フォルダ内)にあります。もし `modules` フォルダが存在しない場合、新規作成してください。
<img src="https://raw.githubusercontent.com/yamahigashi/MayaIntersectionMarker/doc/doc/Install3.png" width="660">

注意: %USERPROFILE%は、現在のユーザーのホームディレクトリに対応する環境変数です。Mayaのモジュールフォルダがこのディレクトリにあることを確認してください。

また、Mayaのモジュールをカスタムの場所で使用する場合は、MAYA_MODULE_PATH環境変数で正しく設定されていることを確認してください。


## サポート環境
- Maya 2027 (Windows / Linux)
- Maya 2026 (Windows / Linux)
- Maya 2025 (Windows / Linux)
- Maya 2024 (Windows / Linux)
- Maya 2023 (Windows / Linux)
- Maya 2022 (Windows / Linux)
- Maya 2020 (Windows / Linux)

他の環境での動作が必要なばあい、ビルド手順を参照しビルドを行ってください。

## 使用方法

Maya Intersection Markerプラグインの使用は簡単です：

1. **メッシュを選択:** 1 メッシュ（自己交差）、2 メッシュ（ペアワイズ）、または 3 メッシュ以上（1 対 N：先頭メッシュ vs 残り全メッシュ）を選択します。

2. **コマンドを実行:** メッシュを選択した後、メニュー `Window > Intersection Marker` を実行するか、コマンドラインまたはスクリプトエディタで `intersectionMarker` コマンドを実行します。
<img src="https://raw.githubusercontent.com/yamahigashi/MayaIntersectionMarker/doc/doc/Menu.png" width="660">


## ビルド手順

このセクションは、プロジェクトに貢献したり、ソースからプロジェクトをビルドしたい開発者向けです。Maya Intersection Markerプラグインをビルドする方法は次のとおりです：


### 事前に必要なもの

* **Visual Studio 2022 (x64)**
* **CMake:** ビルド自動化に使用します。[cmake.org](https://cmake.org/download/) からインストールします。
* **Embree 4.x:** 高性能な BVH / レイトレーシングライブラリです。[RenderKit/embree](https://github.com/RenderKit/embree/releases) からダウンロードし、`lib/embree` に配置します。
* **GLM:** ヘッダーオンリーの C++ 数学ライブラリです。[g-truc/glm](https://github.com/g-truc/glm/releases) からダウンロードし、`lib/glm` に配置します。
* **Autodesk Maya Devkit / SDK:** 対象バージョンの Maya 本体または Devkit を [Autodesk Platform Services](https://aps.autodesk.com/developer/overview/maya-api) から入手します。


### ビルド手順

1. **リポジトリのクローン:** このリポジトリをローカルにクローンします。
2. **依存ライブラリの配置:** Embree 4.x を `lib/embree`、GLM を `lib/glm` に配置します。
3. **対象バージョンの設定:** 単一バージョンをビルドする場合は `build.bat` の `MAYA_VERSION` を編集します。全対応バージョンをまとめてビルド・パッケージ化する場合は `buildAll.bat` を使用します。
4. **ビルドスクリプトの実行:** `build.bat` または `buildAll.bat` を実行すると、CMake による構成・Release ビルド・`modules/` への配置まで実行されます。

### 変更履歴
[CHANGELOG.md](CHANGELOG.md) を参照してください。
