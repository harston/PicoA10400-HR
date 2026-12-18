> ### ⚠️ HEADS UP, TRAVELER!
>
> This is a **fork** of the original repo by Andrea Ottaviani: https://github.com/aotta/PicoA10400
>
> Changes here are highly experimental, occasionally hand-crafted by an AI with more confidence than reading comprehension, and come with an industry-standard **zero guarantee that anything works**. Flash at your own risk, and maybe keep a fire extinguisher nearby (for the vibes, not because Pico boards actually catch fire... probably).
>
> If you still decide to use it, do the right thing and drop a ⭐ on aotta's original repo. He did the actual hard work.

# PicoA10400-HR — what this build gives you

- **Sound in the games that need a POKEY**
  _Titles built around the POKEY chip — **Ballblazer**, **Commando**, **Ace of Aces**,
  **Basketbrawl**, **Apple Snaffle** and the rest — used to run in silence. The chip is
  now emulated in software and every cartridge tested that actually drives one plays
  its music. No extra hardware on **PicoA10400**: the 7800's cartridge audio line was
  already wired on that board and simply unused (the Pico 2 board needs one wire — see
  below). The synthesis runs on the core that sits idle once a game starts, so the
  picture costs nothing for the sound._

  _The emulation has since been rebuilt around how the chip actually works, and that
  turned up two faults rather than rough edges: **everything had been playing an octave
  too low**, and one whole class of sound — the paired 16-bit channels, used by more
  than a quarter of the POKEY library — **made no sound at all**. Both are fixed, along with
  the filters, the noise generators and two-tone mode. The result is checked against
  MAME's own POKEY clock by clock, not by ear._

  _Games written with 7800basic look for the chip before they play: with the POKEY held
  in reset, its random-number register has to read `$FF`. The emulated chip kept
  producing random numbers instead, so those games concluded there was no POKEY and
  stayed silent — **7800 XMAS** among them. It now answers as the chip does, on the
  SuperGame and VersaBoard cartridges, where the cart answers POKEY reads at all; a
  flat 32/48KB cartridge that probes for the chip still finds none. Confirmed on a PAL
  7800._

- **Both POKEYs, where a cartridge carries two**
  _Ten files in the library wire up **two** POKEY chips at once — the "Dual POKEY"
  demos. Only the first was emulated, so nine of them played half their parts and the
  tenth, which puts its chips at `$0800` and `$0810`, played worse than half: the two
  were folded into one register file and overwrote each other. Both chips now sound._

  _It costs the other four hundred–odd POKEY cartridges nothing. The two address pairs
  that actually occur are sixteen bytes apart, so one window serves both chips and the
  bus loops keep the single address compare they always had — and the second chip is not
  synthesised at all until a cartridge actually writes to it. Checked against a second
  emulator as well as MAME: all eight channels agree to within 1 Hz._

  _Hunting the last of it turned up an older fault underneath, one that had been in the
  `$0450` window since it was written: an address could be read while it was still
  settling and a byte would land in the wrong register. That is fixed too, which also
  cleans up a buzz on cartridges that carry a POKEY beside on-cart RAM._

- **FM sound — the YM2151 is emulated**
  _The FM chip from Atari's XM expansion module is carried on the board by a few 7800
  titles — **1942**, **Wonder Boy**, **Pac-Man Collection 40th Anniversary**,
  **Block'Em Sock'Em** and some forty music demos — and all of them used to play in
  silence. It is now emulated in software, again with no extra hardware. There is no
  useful "roughly right" FM, so this is a full port of MAME's core rather than an
  approximation, checked against it sample for sample. The dozen largest images are
  still over the 144KB limit and stay out of reach._

- **SN cartridges run — Eagle's board and its SN76489 sound chip**
  _Eagle's SN board is a 7800 cartridge with a sound chip of its own — Texas
  Instruments' **SN76489**, three square-wave voices and a noise channel — and
  its own bank switching: seven 4KB windows, a fixed bank for the vectors and two
  banks of cartridge RAM. Its `.s78` files now load, bank and play. The chip is
  emulated on the core that sits idle during a game and plays through the same
  audio line as the POKEY — on the Pico 2 board, the one wire described below. Both halves
  follow Ocelot, the emulator written by the board's author — down to the clock
  the chip runs at. Confirmed on a real console with two test programs, one for
  the sound and one for every bank window._

  _One thing from the four hardware rounds this took is worth writing down: a
  cartridge started from this cart's menu begins in the console's **2600 mode**,
  because the menu is a 2600 program and the game is entered without the BIOS.
  Every real 7800 game switches the console into 7800 mode with its first
  instructions, so games do not notice — but a home-made test ROM that skips
  that step runs on every emulator and misbehaves only here._

- **The 7800 goes quiet — the cartridge audio line is no longer left floating**
  _On an Atari 7800 the menu used to hum, and so did every game without a sound chip
  of its own; on a 2600 there was silence. Pin 18 of the 7800 connector — the console's
  audio input — runs straight to the Pico on this board, and the firmware had never
  initialised that pin, so the console's audio input sat on a high-impedance track
  running between two address lines and picked the bus up. It is now held at the level
  a silent POKEY presents, from the moment the cartridge starts. The 2600 connector
  carries no audio line, which is why that console was never affected. Confirmed on a
  real console — and measured rather than guessed: a diagnostic build cycled the pin
  through three idle states and named each one on screen, so a single flash decided
  which one to keep. Sound from the console's own TIA is no quieter than before._

- **Sound on the Pico 2 board too — one wire, and the pin is a setting**
  _The Pico 2 board has no audio line of its own: on the standard Pico footprint the
  cartridge bus takes every pin, so POKEY, YM2151 and SN76489 sound never reached the
  console. One wire fixes that. It runs from pin 18 of the 7800 connector — on the
  cart's 7800 face, the second contact from the end, next to A15 and across a gap from
  A7 — to either **GPIO25**, the pad of the on-board LED on any Pico 2, or, on RP2350A
  clones that bring it out, **header pin 35**, labelled `A3` (GPIO29). An original Pico 2
  has ADC_VREF there, and the board leaves that hole unconnected. The firmware drives
  both pins, started on the same clock edge, so either wire works with no setting at
  all — and two wires would not fight._

  _The choice can be changed without rebuilding: a text file `CONFIG.TXT` in the root of
  the cart's drive with the line `AUDIO_PIN = AUTO`, `GP25`, `GP29`, `BOTH` or `OFF`. It is
  read at power-on and hidden in the menu; no file, or a value the firmware does not know,
  means `AUTO` — GPIO25 and GPIO29 on the Pico 2 board, GPIO29 on PicoA10400 as before. In
  the menu the pins are held low, so the wire does not leave the console's audio input
  floating and humming. A diagnostic build (`build.sh Pico2A10400-16MB-AUDT2`) puts
  3.3 V, 0 V and two 440 Hz test tones on the pins, each named on screen, to check a wire
  with a multimeter and by ear._

  _Confirmed on a PAL 7800 with a black RP2350A clone and the wire on header pin 35.
  Choosing the pin by identifying the board was considered and dropped: the one marker,
  the voltage divider an original Pico 2 has on GPIO29, can no longer be read once
  GPIO29 is the wire._

- **YM2151 demos that showed a picture and played nothing**
  _Eight of the forty-five YM2151 titles read the chip's address port before writing to
  it, and waited for a "busy" flag to clear. That read returned $FF, where bit 7 means
  busy, so the wait never ended and the 6502 stopped at the first register write — while
  MARIA kept painting the title screen that was already up, which is why these looked
  alive and silent rather than crashed. What sits at that address on an XM is a board,
  not a bare chip, and its read side does not come back from the YM2151. Confirmed on a
  real console, with titles that already worked kept as the control._

- **Carts that declare an extra chip now get their real mapper**
  _A cartridge announcing a POKEY or a YM2151 in its `.a78` header was read as a plain
  flat ROM whatever its actual bankswitching, which is why **Wonder Boy** and both
  **Pac-Man Collection 40th Anniversary** dumps never started. Those two header bits
  say what else sits on the board, not how it banks, and are now decoded the way MAME
  does it._

- **Many fixes in cartridge types**
  _Every type's mapping was verified against MAME and the ProSystem emulator, and
  many games work now that would not start at all before — **Double Dragon**,
  **Rampage**, **Alien Brigade** and some **Ikari Warriors** dumps among them._

- **Pitfall II runs — the DPC chip is emulated**
  _**Pitfall II - Lost Caverns** carries a co-processor in the cartridge, not just a
  bankswitching scheme: counters that stream graphics data, and a three-voice music
  generator. The cart used to answer nothing at all for those images. It now plays,
  music included, and so do the other DPC titles — no extra hardware, and it works
  on the Pico 2 board too, because the DPC makes no sound of its own: it hands the
  console a volume level and the game does the rest._

- **Supercharger cassettes play**
  _The Starpath/Arcadia titles — **Communist Mutants from Space**, **Dragonstomper**,
  **Escape from the Mindmaster** and the rest of the tape library — now load and run
  on an Atari 2600, multi-load games included. They never worked on this cart before._

- **UA Ltd cartridges run — 16 more titles**
  _**Pleiades**, **Funky Fish**, **Time Pilot**, **Vanguard**, **Zaxxon**, **Galaxian**,
  **Fathom**, **Gingerbread Man**, **Hobo** and the Brazilian Digivision conversions were
  read as ordinary F8 carts: the menu listed them, they started, and the game did not
  work. They pick a bank through an address below the cartridge window, which nothing
  here had been watching for. **Mickey** wants its two banks the other way round — rename
  that file to `.UAS`._

- **CommaVid cartridges run — 17 more titles**
  _**MagiCard**, **Video Life** and the MagiCard sample programs answered nothing at all:
  the menu listed them, the cartridge started, and the screen stayed black. These boards
  carry a kilobyte of RAM alongside a 2KB ROM, read through one window and written
  through another, and none of that was being served. They run now._

  _A 4KB CommaVid file is not a doubled ROM — it is MagiCard's own save format, a
  kilobyte of stored RAM followed by the program, which is how the sample programs and
  the saved screens are distributed. Those files now show what was saved in them instead
  of a mirror of their own code. No other flashcart firmware this project draws on loads
  them; only Stella does._

- **Amiga's Power Play Arcade cartridges run — 7 more images**
  _The **Power Play Arcade Video Game Album** and the Amiga prototypes built on the same
  board — **3-D Havoc**, **Surf's Up**, **S.A.C. Alert** — were read as ordinary 4K, F8,
  F6 and F4 carts: the menu listed them, they started, and the bank switching did nothing
  at all. This board is the only one here that takes its bank number off the **data** bus
  instead of an address, and it commits the switch on the reset vector itself — which is
  exactly how a game lands on the entry point of the bank it is jumping into._

  _The complete 32KB dump of the album — all eight games — was not even on the list of
  things to fix: it had been sitting there as an F4 cart, and only re-measuring the whole
  library turned it up. One warning: the 16KB dump of the same album is **partial**. Its
  own menu points at banks that are not in the file, and no firmware can repair that._

- **Star Castle Arcade starts at all — 15 images, 30 files**
  _The Harmony cartridge these builds were written for can keep a high-score table in its
  own flash, and the game asks for that table **on the way in**, about two seconds after
  power-on. It asks by reading one address and waiting for the cartridge to say "not busy
  any more". Nothing here answered that address, so what went out was the plain ROM byte
  underneath it — and in every bank of every copy in the library that byte happens to have
  the "busy" bit set. The game sat on its waiting screen for good; the loop it waits in
  has no other way out written into it._

  _The cartridge now says "done, nothing transferred", which is what a real Harmony says
  once a transfer has finished, so the game goes through and plays. **The score table is
  saved too**, in a file on the cartridge's own USB drive — see the next entry, which is
  where that mechanism came from. Confirmed on a real console._

- **The 7800 High Score Cart works, and scores survive the power going off**
  _The High Score Cart is a pass-through cartridge Atari sold for the 7800: games call into
  its BIOS to keep one shared table of initials and scores. This board now **is** one. Both
  windows the real cartridge answers are emulated — 2 KB of battery-backed RAM at `$1000`
  and the 4 KB BIOS at `$3000` — and the BIOS is built into the firmware, so there is
  nothing to copy; drop an `HSC.ROM` in the root only if you want to override it. 134 of
  the 180 files that ask for one are covered. Confirmed on a real console._

  _The table lives in `/.save_hsc.data`, an ordinary 8 KB file on the cartridge's own USB
  drive that you can see, copy and back up from a PC — not a hidden corner of flash. Star
  Castle Arcade's save uses the same mechanism in `/.save_fa2.data`. Both are kept out of
  the menu listing so they do not clutter the browser. Writing them does not disturb the
  game: the core driving the cartridge bus never reads flash, so it keeps answering the
  console for the ~26 ms an erase takes._

  _One thing from the six hardware rounds this took is worth writing down, because nothing
  in the source hinted at it. A 6502 store through an index register — `STA $10B3,X`,
  `STA ($A6),Y`, which is how the BIOS writes every game entry and every score — spends its
  second-to-last cycle **reading** the address it is about to write. When the index does not
  cross a page boundary, that read and the write share one address; the firmware was holding
  the data bus "until the address changes", so the entire write cycle passed inside that
  hold and was never sampled. Only plain `STA` stores, which have no such cycle, ever
  reached the table. It is the only window in the firmware that is read and written at the
  same addresses — every 2600 RAM scheme has a separate write port — so nothing else could
  have shown it._

- **Six more bankswitching schemes answer the bus at all — 19 more files**
  _`DF`, `DFSC`, `EFSC`, `0840` and the Wickstead Design board behind **Pursuit of the
  Pink Panther** were *recognised* by the firmware and then not emulated. The cartridge
  did not misbehave — it stayed silent and the screen stayed black. They all run now._

  _`DF` had a second problem underneath the first: the firmware looked for the wrong
  four-character signature, so a `DF` cartridge had never been detected at all. Four
  files in the library were dead for that reason alone, and nothing reported it._

  _The Pink Panther prototype was the one with teeth. Its board delays every bank switch
  by four cycles, so the jump instruction that triggers the switch still finishes reading
  itself out of the **old** bank and only its destination comes from the new one. Get
  that wrong and the game does not degrade — it falls over within a few frames. The only
  dump in circulation is also a known bad one, with two of its eight 1KB segments
  swapped, which the firmware now puts back._

  _Still honestly broken: **BF** and **BFSC** cartridges are 256KB and the ROM buffer is
  144KB, so they stay marked in red and unusable. There are eight such files and every
  one of them is a bankswitching test program rather than a game._

- **Boulder Dash and the other 3E carts run — 22 files that were dead on selection**
  _The `3E` board is Tigervision's, with a bank of RAM added: half the cartridge window
  is switchable and can hold either program or memory, and the games built on it —
  **Boulder Dash** in all its forms, **Not Boulder Dash**, a **Castlevania** scrolling
  prototype — use that RAM for the playfield they scroll. The firmware had been
  *recognising* these carts since the day it was written and had never had a line of code
  to actually serve one, so the menu listed them, offered them, and the screen stayed
  black on every single one. They run now._

  _Five more of them, all 128KB, were not even recognised: that size was only ever
  checked for two other board types. And the test that spots a `3E` cart was too narrow
  in one direction and too wide in the other, so it is now both rules at once — the old
  one still catches the Castlevania prototype, the new one catches the three 128KB
  builds, and neither alone catches all of them._

- **H.E.R.O. and Ms. Pac-Man from JVP run — and Tarzan gets its missing quarter**
  _The Brazilian **JVP** conversions of **H.E.R.O.** and **Ms. Pac-Man** were read as
  ordinary F8 carts and never switched a bank once — the whole game ran out of the first
  half of the ROM. Their board picks a bank through an address below the cartridge
  window, the same trick as the UA carts above, so it now rides that same code._

  _The **Tarzan** prototype is a subtler case. Its four banks are selected by four
  addresses, and two of the four happen to be the ones an F6 cart uses, for the same two
  banks — so the game booted, looked nearly right, and one of its four banks was simply
  unreachable. Nothing reported that; it just behaved wrong. Note the library also holds
  a version of Tarzan rebuilt for a real F6 board, and that one is left alone._

- **Bankset cartridges run on the 7800 — 9 more files, StoneAge among them**
  _A Bankset cart holds two complete images in one file: one for the processor, one for
  the video chip, at the very same addresses, and the console's HALT line picks between
  them. The official Bankset test suite and **StoneAge (Final)**, a finished homebrew
  game, were read as ordinary flat carts, so the half meant for the video chip was being
  fed to the processor. All nine files that fit in memory run now, picture and sound._

  _Getting there needed one thing no source documents: the HALT line has to be trusted
  only after it has stayed asserted for several bus accesses in a row, because the
  processor keeps using the bus for a moment after the video chip has claimed it. The
  official RAM test demo then needed two further rounds before its music came back — it
  plays its song out of cartridge RAM, and the cart was losing every write the 6502 makes
  with an indexed address. That demo still shows a little flicker on its on-screen text._

  _The five 2x128K titles — **Bubble Bobble** among them — do not fit: 256KB of image
  cannot coexist with everything else in the RP2040's 256KB of RAM, so those load the
  processor's half only and run with the wrong graphics. Bankset needs the HALT line,
  which the Pico 2 board does not have: there these carts run with the wrong graphics
  too (see below)._

- **Three more cartridge types supported**
  _**mRAM** and **VersaBoard** on the 7800, **4KSC** on the 2600 — boards the cart
  simply did not answer before, so they showed nothing at all. The **Rescue On
  Fractalus** prototype is the pick of the bunch; the rest are demos that finally
  scroll the way they were meant to. Each one follows MAME's own decoding, and the
  address mapping was checked against it exhaustively before anything was flashed._

- **Many flickering artifacts are fixed**
  _Reading the bus at the wrong point in the CPU's write cycle caused flickering
  artifacts during gameplay; with that fixed you should get a visibly cleaner picture._

  _Two more were tracked down on a real console afterwards. Cartridges with a POKEY
  showed brief flickering lines — **Bentley Bear's Crystal Quest**, **Donkey Kong
  PK-XM**, **Commando** — which are gone now that those carts run the faster clock the
  FM ones already used. And the cartridge's data lines had been driven at the chip's
  default strength since the project began, which turned out to be marginal for this
  bus: the title that streams data hardest, **LZSS Player**, would not start at all.
  Driving them harder fixes it. Both were established by shipping builds that changed
  one thing at a time and testing them on the console, not by reasoning about it._

- **ROMs of unusual sizes now run**
  _Carts other than 16/32/48KB — 8KB and 28KB among them — used to give a white
  screen. They are now mapped the way real hardware does it, whatever the size._

- **Large ROMs instead of an error**
  _Images over 144KB are no longer refused: they load truncated and are clearly
  colour-marked in the listing, so you can just try them. False warnings for `.a78`
  files that fit exactly are gone too._

- **15MB of room on a Pico 2 board that carries a 16MB flash chip**
  _The Pico 2 build reserves 3MB for ROMs, because a real Raspberry Pi Pico 2 has
  4MB of flash in total. The RP2350A clones sold with a 16MB chip were getting the
  same 3MB, and there are now images for them that give them **15MB**:
  `Pico2A10400.ino_16MB.uf2` and, for an NTSC set, `Pico2A10400.ino_16MB_NTSC.uf2`.
  Nothing in the firmware changes — the size of the ROM filesystem is fixed when
  the image is built, which is exactly why it takes an image of its own. The Pico 2
  board therefore has four: PAL and NTSC, each in a 4MB and a 16MB version._

  _**Format the drive after flashing it.** The size of a filesystem is written on
  the flash and does not grow because the partition did. And do not put a 16MB
  image on a real Pico 2: its filesystem would run off the end of the chip. The
  menu still lists 85 entries per directory, so the extra room is a reason to use
  subdirectories, not a reason to stop._

- **A menu with room for the names: 32 characters per row instead of 12**
  _The row is four times as wide as the one the original menu draws, so most titles
  are simply readable instead of cut to a guess. A page holds nine entries and a
  footer; the header shows the firmware version at the top level and the path below
  it, the footer the page number and how much of the directory is on screen._

  _Every row begins with a mark that says what the entry is — `/` a directory, `^` the
  way up, `+` a file, `X` a file the cart cannot use. The mark is not part of the name:
  it does not sort, does not scroll with it and cannot be truncated. It carries what
  the colour carries, which is what matters on a monochrome set and over RF, where the
  colour of a one-pixel-wide stroke does not survive._

  _The kernel that draws it is PlusCart's (United Carts of Atari, GPL-3); its source,
  and the proof that our copy differs from it by three bytes, are in `menu32_rom/`._

- **A Pico 2 loads ROMs up to 384KB whole**
  _The ROM buffer was 144KB on both boards — most of what an RP2040 has, but less
  than a third of an RP2350. On the Pico 2 it is now 384KB, which holds every image in
  the library the chip can hold at all: the sizes above 144KB are 256, 272 and 316KB,
  and the next one up, 480KB, is more than the whole of its RAM. The RP2040 board keeps
  144KB._

- **SuperGame carts get the board their header asks for — 1942, A.R.T.I, Castle Storm, Karateka**
  _A SuperGame cartridge was matched to a board by its size alone, and anything over
  128KB went to the 9-bank board written for Alien Brigade. **1942** and **A.R.T.I** —
  256KB with RAM on the cart — fetched their reset vector from the wrong bank and never
  started, even once the Pico 2 had room for them. The header says which board a cart
  is, and that is now what decides, as it does in MAME._

  _The plain SuperGame board had the opposite fault: it was written for exactly 128KB,
  so every 64KB title read its reset vector from past the end of its own image.
  **Karateka**, **Tank Command**, **Water Ski** and **RealSports Baseball** had never
  started on either board. Its banks are now sized from the image. On the Pico 2 the
  same loop also served ROM where the header puts a POKEY; that is fixed too._

  _Confirmed on a PAL 7800: **1942**, **A.R.T.I**, **Black Forest**, **Castle Storm** and
  **Karateka** start and play (the 256KB ones on the Pico 2 board only). Tank Command,
  Water Ski and RealSports Baseball exist only as NTSC dumps and show the usual faults
  of an NTSC game on a PAL console. **Bomber Hero** now starts too, but after a long
  session it can stop at its own red error screen, for a reason not yet found._

- **ARM cartridges are named and refused instead of hanging the console**
  _DPC+, CDF, CDFJ and CDFJ+ cartridges — the formats of the Champ Games releases and
  of batari Basic's DPC+ kernel — carry a program for the ARM chip on a Harmony
  cartridge, and so do BUS, ELF and ACE images. This board has no such chip, and the
  firmware did not know these formats at all: a 32KB image was started as an ordinary
  F4 cart, a 64KB one as F0, and every one of them hung the console. The test library
  holds about 1,260 such files._

  _They are now recognised by Stella's signatures and marked in the menu — `X` and `A`
  in the two mark columns, in the red of a file the cart cannot use — and choosing one
  only says why: the footer reads, for example, `CDFJ+ ARM CART - NOT SUPPORTED` until
  the cursor moves. Running them would need the Pico to execute that ARM program itself,
  which is a separate and much larger project._

  _Recognising them costs the menu almost nothing. Every Harmony image starts with an
  ARM instruction that jumps over its driver's data, so the cart reads 64 bytes of each
  file and looks deeper only when that instruction is there: a folder of 84 ordinary
  32KB games lists in 8 ms, a folder full of ARM games in about 0.2 s. Confirmed on both
  boards on a PAL 7800._

- **DPC+ games that never call their ARM program run — 22 images**
  _Not every DPC+ cartridge uses the ARM chip. **Chaotic Grill**, **Chaos Griller**,
  **Zarvox**, **Bigger Bitmaps**, the **Boulder Dash** demo and Harmony's own test
  programs only drive the cartridge's data fetchers, random number generator and music
  generator from the 6507, through registers. Those now run, on a bus loop of their own.
  The menu tells them apart by looking for a write to the register that starts the ARM
  program; the ones that do call it are still marked and refused, as above. The register
  logic follows Stella and is checked against Gopher2600: 1200 frames of each of the 22
  games, about 248 million bus bytes, not one different, music included._

  _Confirmed on both boards on a PAL 7800, each game as Gopher2600 shows it. PicoA10400
  took longer: on it none of them started until the cart was made to record what it
  actually put on the bus. On a 7800 the address lines briefly show another address
  between two cycles at the same one; the loop took that for a console cycle, did its
  music arithmetic there, and the slower RP2040 missed the next access. The music now
  runs on the core that is idle during the game, and a rare write that lands where many
  data fetchers point at once no longer holds up the bus — that one had scrambled
  Bigger Bitmaps' later pictures._

- **Atari 2600+ and 7800+: one game straight from the `/PLUS/` folder**
  _The 2600+ and 7800+ never run code from a cartridge: a reader in the console copies
  it over the bus and an emulator plays the copy, so a menu cannot work there. Put a ROM
  in a folder named `/PLUS/` on the cart's drive and the cart is that game from the
  moment it is switched on — no menu. With several files the first by name is used; an
  empty folder, or one holding only files the cart cannot use, changes nothing. With a
  PC attached the menu comes back as always, and while a `/PLUS/` game runs the USB
  drive is read-only. Switch the cart on about a second before the console._

  _Confirmed on an ordinary PAL 7800 with both boards: the game starts instead of the
  menu. Not yet tried on a 2600+ or 7800+, which is what it is for._

- **The USB drive shows up on a Mac**
  _On a Mac the cart appeared as a serial port only and its drive never mounted, so
  there was no way to copy ROMs onto it; Windows and Linux were fine. The cart had been
  describing itself to the computer before the drive was ready, and macOS keeps the
  first description it reads. The cart now joins the USB bus only once the drive is
  part of it._

  _Confirmed on a Mac with both boards. The drive still appears on Windows, and a
  `/PLUS/` game still starts on a PAL 7800._

- **Double Dragon and Rampage: the bank switches only where the cartridge decodes it**
  _These two Activision carts change their graphics bank when the game writes to one
  small window, `$FF80-$FF8F`. The cart had been taking a write-like signal anywhere
  in the top 8KB as a bank switch. On one tester's cartridge the game played on while
  the level backgrounds turned to garbage, and a stray signal of that kind is the
  likely cause. The cart now listens to that window only, as the real cartridge and
  MAME do._

  _Checked on a PAL 7800 with both boards: both games still run. Whether it cures the
  cartridge that showed the garbage is not confirmed yet. Both games need a two-button
  7800 controller to punch and kick: with a one-button 2600 joystick the character
  walks but does not fight, on any cartridge._

- **The menu tells you which firmware is on the cart**
  _At the top level the header now reads `PicoA10400-HR 10.89  (AOTTA 1.0)`
  (`Pico2A10400-HR` on the Pico 2 board): the board, this fork's release and the
  upstream release it is built on. Every earlier build said `v10`, so a photo of the
  screen could not tell one release from another. The numbering carries on from
  there: `10` is that `v10` and the part after the dot counts the releases — 10.88
  was the one after 0.87._

- **Bankset cartridges start on the Pico 2 board**
  _On the Pico 2 board no Bankset cartridge started at all. The cart left out the top
  address line when it worked out which byte to serve, so a 2x32K cart never answered
  and the larger ones served the top quarter of the image from the wrong place — even
  the address the console starts from. The cart now reads the whole address._

  _The picture is still wrong there, and will stay so: the board has no HALT line, so
  the cart cannot tell the processor from the video chip and always serves the
  processor's half. But the games run. Checked on a PAL 7800 with a black RP2350A 16MB
  clone: all six test files start, the test demos show their background colour without
  text and play their sound, the RAM demo plays its song out of cartridge RAM, and
  **StoneAge** plays its music with scrambled graphics. The PicoA10400 board is
  unchanged._

- **Easier browsing**
  - _The listing is sorted: directories first, then alphabetically._
  - _Subdirectories no longer vanish in folders holding hundreds of files._
  - _A name too long even for the wider row scrolls under the cursor._
  - _Long ROM names display and load correctly — now up to 127 characters._

  _That last limit had been 79, and in a full library about one file in eight is longer
  than that. Every one of them was listed as a broken row: it sorted to the top, would
  not scroll and would not start — while the game itself was perfectly fine. It took a
  console to find, because nothing in the firmware reports it. A name too long for the
  new limit is now drawn as `NAME TOO LNG` in the colour oversized ROMs get, so a name
  the cart cannot read says so instead of posing as a file you can pick._

  _And picking an entry the cart cannot open no longer hangs it. That used to need a
  power cycle, and you could trigger it just by changing files over USB while the menu
  was still on screen._

- **Stability**
  Several buffer overflows were fixed, including one where a large ROM corrupted the
  USB drive until the next power cycle. The emulation clock was lowered to 250MHz
  after measurements showed a higher one bought no timing margin at all, so the chip
  runs cooler and calmer — with one exception since added: cartridges carrying a POKEY
  or a YM2151 run at 300MHz, because on those the extra margin turned out to be worth
  something on screen.

_On an Atari 7800, insert the cart with its **2600 face** to play 2600 games and with
its 7800 face for 7800 games. The menu works either way, but a 2600 game on the 7800
face fights the console over three address lines and misbehaves._

_Supercharger titles run on an Atari 2600; on an Atari 7800 in its 2600 mode they
do not, and that one is not solved._

_A few music demos — **Bloodfighter**, **LZSS Player**, **RMT POKEY Player**, **White
Lamp** — show a narrow band of smearing down the left edge of the picture, about a
seventh of the screen wide. It is still there and it is not for want of looking: the
clock in both directions, the audio pin, the sound synthesis, the cartridge's POKEY
window, the bus timing and all four available drive strengths were each tested
separately on a real console, and none of them moves it. An emulator does not
reproduce it either. Whatever it is, it is not in the firmware, so it is out of reach
from this side._

_Not fixed, and out of the cartridge's reach: an NTSC ROM on a PAL console may run
too fast and show interference along the bottom of the screen — use a PAL version
where one exists. Some 2600 schemes stay out of range for a harder reason — **CDF** and
**CDFJ** cartridges, and the **DPC+** ones that call their ARM program, expect a processor
in the cartridge to run it, which is what a Harmony has and this board does not. The menu
marks them and refuses them instead of hanging (see above)._

_The audio line is wired on the board only on **PicoA10400**. On **Pico2A10400** the
POKEY, YM2151 and SN76489 sound needs the one wire described above, and without it the
board stays silent; DPC music is the exception and plays on both boards without it, for
the reason given above._

_The DPC music generator is driven from a free-running clock rather than from the
console's own cycles. Games where music is an accompaniment — Pitfall II among them —
do not care. The few DPC **music demos**, which carry no graphics at all and tie their
display to the music, can come up differently from one power-on to the next._

_Tip: the menu background tells you which build is flashed — the PAL build paints it
**navy blue**, and the NTSC build's background byte means a different colour on a PAL
set. Handy, since a region mismatch is easy to create and otherwise looks like a
fault._

# PicoA10400

Flashcart for Atari 2600 and Atari 7800 based on Pico "Purple" clone, easy to build and cheap.
This is a "double-face" flashcart, it could be used for both Atari 2600 and Atari 7800, simply rotating it and inserting the cart in different Atari!!
It doesn't support all bank-switching schemas, but enough to enjoy your A2600 / A7800 with a single flash-carts!!

A special thanks to other opensource project for Atari multicarts from which i got a lot of info, ideas and also code:
https://github.com/robinhedwards/UnoCart-2600

https://github.com/karrika/Otaku-flash

![ScreenShot](https://raw.githubusercontent.com/aotta/PicoA10400/main/pictures/picoA10400_06.jpg)

**WARNING!** "purple" Pico has not the same pinout of original Raspberry "green" ones, you MUST use the clone or you may damage your hardware.
Also note that the battery used is a RECHARGEABLE LIR2032, if you want to use a NON reachargeable battery you must add a diode in circuit!!!

Tested only on PAL consoles so far, feel free to send comments and feedback on AtariAge thread:
https://forums.atariage.com/topic/374297-picoa10400-preview/

**NOTE** Please look at picture for soldering side of the components, or your shell won't close!! they are different from the pcb mask!!!

![ScreenShot](https://raw.githubusercontent.com/aotta/PicoA10400/main/pictures/picoA10400_01.jpg)
![ScreenShot](https://raw.githubusercontent.com/aotta/PicoA10400/main/pictures/picoA10400_02.jpg)
![ScreenShot](https://raw.githubusercontent.com/aotta/PicoA10400/main/pictures/picoA10400_03.jpg)
![ScreenShot](https://raw.githubusercontent.com/aotta/PicoA10400/main/pictures/picoA10400_04.jpg)

Also added a Raspberry Pico 2 version, relative files are named Pico2A10400. It works but consider its smaller flash size for roms (3mb):

![ScreenShot](https://raw.githubusercontent.com/aotta/PicoA10400/main/pictures/Pico2A10400.jpg)

Gerbers file are provided for the PCB, add you pico clone, and flash the firmware ".uf2" in the Pico by connecting it while pressing button on Pico and drop it in the opened windows on PC.
After flashed with firmware, and every time you have to change your ROMS repository, you can simply connect the Pico to PC and drag&drop "BIN" files into.

**NOTE 2** Due to different timing of PicoA10400 and the Atari consoles, that can't be resetted, the flashcart MUST BE POWERED ON (with POWER SWITCH ON CART) BEFORE POWERING THE CONSOLE!!! Also, some games and ALL A7800 GAMES NEEDS THAT THE CONSOLE IS POWERED OFF THEN POWERED ON TO START!!!!

Even if the diode should protect your console, **DO NOT CONNECT PICO WHILE INSERTED IN A POWERED ON CONSOLE!**

19th january 2025: added Pico 10400 Alternative Version by XAD, with improvements in pcb and shell: https://www.nightfallcrew.com/17/01/2025/picoa10400-flashcart-for-atari-2600-7800/
![ScreenShot](https://raw.githubusercontent.com/aotta/PicoA10400/main/pictures/picoA10400_08.jpg)
