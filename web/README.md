# ForestPilot · Přehrávač průletu

| Záznam | Délka | Čas | Co uvidíš |
| --- | ---: | ---: | --- |
| Průlet lesem | 20,0 m | 1,71 s | Klikatá trasa mezi kmeny jehličnanů. |
| Průlet budovou | 21,6 m | 1,85 s | Tři dveřní otvory mezi chodbami a místnostmi. |
| Překážková dráha | 27,8 m | 2,38 s | Dva podlety, přelet bloku a dvě brány na opačných stranách haly. |

Záznamy začínají za letu a modelovaná rychlost podél 3D trasy je **42 km/h (11,67 m/s)**. Model snímá při 40 Hz, aby mezi běžnými snímky uletěl přibližně 29 cm. K prohlídce map a manévrů můžeš použít přehrávání **0,1×** nebo **0,25×**.

Scénáře přehraješ v pohledu za dronem nebo v FPV. Stejná časová osa řídí paprsky LiDARu, řez obsazenosti, mračno bodů, půdorys a výškový profil. U dráhy můžeš skočit přímo na manévr a sledovat, jak se mění výška i boční poloha. Panel **Jak vzniká mapa** ukazuje zásahy, změny voxelů a souhrnný stav mapy.

**Výpočetní náročnost** uvádí skutečně změřený čas lokálního výpočtu. U každého snímku odděluje průsečíky paprsků od voxelové integrace. Zobrazuje také medián, 95. percentil, počet paprsků a celkový čas přípravy dat před zápisem souboru. Časy závisejí na stroji a jeho vytížení. Přehrávač načítá měření ze záznamu. Jeho vykreslovací výkon ani výkon řídicího systému dronu do těchto měření nevstupuje.

## Rychlostní test na 100 m

Sekce **Test 100 m** porovnává nejrychlejší úspěšný pokus s prvním chybným. Koridor má tři střídavě umístěné překážky u 23, 49 a 75 m. Po detekci předním paprskem model otestuje, která strana je pozorovatelná a volná s rezervou 0,74 m. Boční přesun generuje funkce `rest_to_rest` z plánovače. Pokus projde, pokud u všech překážek zachová odstup a dobrzdí do 100 m ve všech 12 posunech fáze LiDARu. Přehrávač umožňuje skočit na úhyb nebo na výsledek.

Vstupní měření vzniklo při přehrání 26,052 s dat simulovaných senzorů z Gazeba v ROS 2. Běh používal Docker se 4 CPU a 1 GiB paměti. Ve stejné izolaci proběhl samostatný test 80 integrací hloubky a LiDARu. Reakční rozpočet 100m modelu tvoří perioda mapy 630 ms, p95 stáří vstupu mapy 96 ms a p95 času od diagnostiky mapy ke kandidátovi 577,29 ms. Čas detekce a ověření volné strany závisí na fázi skenu. Dosah 8 m a limit zrychlení 0,8 m/s² vycházejí z nastavení. Limit zrychlení se používá pro boční úhyb a podélné brzdění, které v tomto testu probíhají odděleně. Test rozšiřuje rychlost a horizont pouze ve své instanci `MotionLimits`.

Pokusy jsou odstupňované podle podélné nájezdové rychlosti od 1 do 42 km/h po 0,5 km/h. Telemetrie v úhybu ukazuje celkovou rychlost včetně boční složky. Při 5,0 km/h model projel celý koridor. První neúspěšný pokus při 5,5 km/h končí na 48,26 m před druhou překážkou, kde modelu chyběl boční odstup. Samostatná kontrola brzdné funkce ověřuje i rychlostní strop používaného profilu. Fyzický let a skutečný palubní počítač se v této sérii neměřily. [Postup měření a exportu](../simulation/README.md#measure-the-100-m-speed-study)

## Spuštění na počítači

Použij Node.js 20.19+ nebo 22.12+ a spusť z kořene repozitáře:

```powershell
cd web
npm ci
npm run dev
```

Otevři adresu vypsanou Vite, obvykle `http://localhost:5173/`. Pro 3D pohled potřebuješ prohlížeč s WebGL 2. Mapy a telemetrie fungují i na zařízení bez této podpory.

## Vlastní záznam

Z kořene repozitáře spusť v Pythonu 3.10+:

```powershell
python simulation/record_forest_replay.py --length 20 --speed-kmh 42 --seed 27 --profile --output muj-prulet.json
python simulation/record_forest_replay.py --scenario building --profile --output moje-budova.json
python simulation/record_forest_replay.py --scenario course --profile --output moje-draha.json
```

**Otevřít záznam** v přehrávači načte vybraný JSON v prohlížeči. Soubor zůstává na tvém počítači. Bez `--output` generátor zapíše zvolený scénář do `web/public/recordings/`. Volba `--profile` přidá naměřené časy. Rychlost můžeš zadat přes `--speed-kmh`. Alternativní volba `--duration` nastaví délku záznamu v sekundách a použije dřívější postupné zrychlení a zpomalení. Geometrie, jednotlivé polohy, odrazy a přírůstky mapy jsou při stejných parametrech opakovatelné.

Generátor používá samostatný model plynulé trajektorie a průsečíků paprsků s kmeny, podlahou, stěnami a překážkami podle scénáře. Oba interiéry sdílejí geometrii pro vizualizaci, snímání a kontrolu trasy. Generátor ověřuje dráhu i spojnice uložených poloh proti boxům rozšířeným o 0,30 m. Mapu ukládá po snímcích jako změny volných a obsazených 3D voxelů. Prohlížeč interpoluje polohu mezi uloženými snímky a načítá měření i změny mapy. Formát přehrávače je ForestPilot Replay JSON v1. Export z ROS bagů nebo běhu PX4/Gazebo by potřeboval převod do tohoto formátu.

## Statická verze webu

V adresáři `web` spusť `npm run build`. Výsledný `web/dist` obsahuje stránku, textury, tři ukázkové záznamy a oba výsledky rychlostního testu. Dá se nasadit na statický webhosting, případně lokálně otevřít pomocí `npm run preview`.

Textury jsou od Poly Haven pod licencí CC0. [Forest Floor](https://polyhaven.com/a/forest_floor), [Pine Bark](https://polyhaven.com/a/pine_bark) a [Pine Tree 01](https://polyhaven.com/a/pine_tree_01).

Ilustrační snímek v úvodu je uložený jako [`forest-cover.webp`](public/forest/forest-cover.webp) a vznikl pomocí vestavěného ImageGenu.

> Vytvoř širokoúhlý filmový snímek pro úvod webu ForestPilot. Pohled nízko mezi vysokými kmeny středoevropského jehličnatého lesa, mechem a lesní půdou. Úzká pěšina vede do hloubky obrazu. V pravé střední třetině letí malý tmavý kvadrokoptérový dron. Teplé podvečerní světlo proniká zprava mezi kmeny a rozpouští se v mlze. Spodní levá část zůstává klidná a tmavá kvůli titulku. Přirozená filmová fotografie, temná olivová zeleň, tlumená měď a jantar, bez textu, loga nebo grafiky.
