# House Cellars — BasementFloors plugin

Source code of `BasementFloors.dll`, the RE_Kenshi plugin of the Kenshi mod
[House Cellars](https://steamcommunity.com/sharedfiles/filedetails/?id=3845382276).

The mod adds cellar versions of vanilla player houses. The building data and models live in the mod itself;
this plugin adds the floor **−1** to the game's floor switcher so the cellar can be seen and used.

## What the plugin does

- **Floor −1.** "Floor down" on floor 0 next to a cellar building switches to −1. Everything of the building that
  is centred above its cellar ceiling (ground floor, walls, roof, furniture standing there) is hidden; the cellar,
  its stairs and the terrain mask stay.
- **Scene scan.** A house loaded from a save (or placed with the in-game editor) draws its interior as scene
  entities that are not in its part list. On −1 the plugin also hides every scene entity centred inside the
  house footprint above the cellar ceiling (characters and their gear are kept).
- **Mouse and build mode on −1.** Clicks and placement rays that would stop on the hidden ground floor are moved
  down to the cellar floor, so characters can be ordered around and things can be built in the cellar.
- **Auto switch.** A selected character going down into a cellar switches to −1; when no selected character is
  down there any more, the view goes back to floor 0.
- **Save/load safe.** Everything the plugin keeps between frames is dropped when a save is loaded or the world is
  reset.

## How a building is recognised

The plugin reads the names of the building's parts (FCS / game data):

| Part name | Meaning |
|---|---|
| `[cellar] ...` | part of the cellar; stays visible on −1 |
| `[cellar-host] ...` | ground floor over the cellar; marks the building as a cellar building, hidden on −1 |
| `... floor ... {poly:x,z;x,z;...}` | on a `[cellar]` floor part: the exact cellar outline in the building's frame |
| `[wide]` | the cellar reaches outside the building (cellar entrance); its terrain mask is shown only on −1 |

## Requirements

- Kenshi 1.0.65 (tested on the Steam build; the plugin refuses to start on other versions)
- [RE_Kenshi](https://github.com/BFrizzleFoShizzle/RE_Kenshi) 0.3.5 with KenshiLib

## Building

1. Visual Studio 2019 or its Build Tools with the **v142** x64 toolset. Newer toolsets change how KenshiLib's
   headers lay out the game's classes — stay on v142.
2. [KenshiLib](https://github.com/KenshiReclaimer/KenshiLib) with the dependencies of its examples
   ([KenshiLib_Examples_deps](https://github.com/BFrizzleFoShizzle/KenshiLib_Examples_deps): KenshiLib headers,
   Ogre headers and libraries) and the boost 1.60 headers. Put them under `deps\` or point `KENSHILIB_DEPS` /
   `BOOST_ROOT` at them (see the top of `build.bat`).
3. Run `build.bat`. The result is `build\BasementFloors.dll`.

The mod loads the plugin through its `RE_Kenshi.json`:

```json
{ "Plugins": ["BasementFloors.dll"] }
```

## License

GPL-3.0 (see `LICENSE`), as required by KenshiLib, which this plugin is built on.

Thanks to the authors of RE_Kenshi and KenshiLib.
