# AHC065

## history

- v1: 縦横でマンハッタン距離で移動(提出: 763,584,949, 予測: 763,624,198)
- v2: 1手操作で数値が小さい物が搬入口に近づいている操作を選択する(提出: 835,619,359, 予測: 835,526,533)

## command

- 1テストケース実行

```
cargo build
cat .\in\0000.txt | .\target\debug\ahc065.exe > .\out\0000.txt
```

- 一括実行

```
cargo build
python .\simulator.py
```