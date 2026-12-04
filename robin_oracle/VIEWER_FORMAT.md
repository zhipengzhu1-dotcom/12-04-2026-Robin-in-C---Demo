# Viewer scripts

A viewer script stands in for the person at the window: where their camera is, what they ask for, and whether they approve. It makes a run of Robin's behaviour repeatable without a window, so her reactions and her learning can be measured.

## File (`viewers\*.viewer.txt`)

UTF-8 text, LF line endings, fields separated by a single TAB. Lines starting with `#` and empty lines are ignored. Times are seconds from the start of the run. Lines of one kind are in time order.

```
length<TAB>SECONDS
rapport<TAB>VALUE
mood<TAB>BRIGHT<TAB>ENERGY<TAB>SETTLED
camera<TAB>T<TAB>ex<TAB>ey<TAB>ez<TAB>tx<TAB>ty<TAB>tz
focus<TAB>T<TAB>0 or 1
request<TAB>T<TAB>NAME
like<TAB>T
dislike<TAB>T
like_when<TAB>NAME
dislike_when<TAB>NAME
```

- `length` is how long the run lasts.
- `rapport`, if present, sets her rapport with this viewer at the start of the run (0 = a stranger, 1 = as comfortable as she gets), replacing whatever the profile holds. Without it the run starts from the profile, or from 0 when there is no profile.
- `mood`, if present, sets the three parts of her mood at the start of the run, each 0 to 1 (a low `ENERGY` stands for the end of a long session). Without it the run starts from her ordinary starting mood.
- `camera` gives the camera's eye position and the point it looks at, in world units (MMD units: she stands at the origin facing -Z and is about 20.9 tall; her head is near y = 17.6). Between two `camera` lines both points move in a straight line at constant speed. Before the first line and after the last, the nearest line holds. Every script has a `camera` line at time 0.
- `focus 0` means the viewer has gone away (the window lost focus or was minimised) until a later `focus 1`. The viewer is present from time 0 unless a line says otherwise. While the viewer is away the camera lines still apply but nobody is watching.
- `request` is the viewer asking for a named action at that time, the same as pressing its key in the window. `NAME` is an action name the program accepts.
- `like` and `dislike` are the viewer's approval or disapproval at that time, the same as pressing the feedback keys. Each applies to what she is doing at that moment, or to what she last finished if she is between things.
- `like_when` and `dislike_when` make the feedback follow her behaviour: every time the behaviour or action called `NAME` begins, the viewer gives that feedback one second later. These lines have no time.

The viewer counts as active whenever the camera is moving or a `request`, `like` or `dislike` happens. A present viewer whose camera has not moved is present but still.

## Running one

`rv_alivedump --viewer FILE --out FILE.csv [--seed S] [--profile FILE]`

- With `--profile`, her rapport and everything she has learned are read from that file if it exists and written back when the run ends. Without it the run starts fresh and saves nothing.
- The same script, seed and starting profile give the same CSV byte for byte.

## Columns the CSV must add

One row per simulation step, as before. These names are fixed because the checks are scripted against them.

| Column | Meaning |
|---|---|
| `rapport` | 0 to 1 |
| `mood_bright`, `mood_energy`, `mood_settled` | her mood, each 0 to 1 |
| `register` | `composed`, `performing` or `playful` |
| `behaviour` | name of the idle behaviour or action in progress, empty when she is simply attending |
| `reaction` | name of her current reaction to the viewer (for example a greeting, a startle), empty when none |
| `view_present` | 1 while the viewer is present, 0 while away |
| `view_distance` | camera eye to her head, in units |
| `view_azimuth` | where the camera is around her relative to the way her body faces, in degrees: 0 in front, 180 behind, positive to her left |
| `view_elevation` | angle of the camera above (+) or below (-) the height of her hips, seen from her, in degrees |
| `view_speed` | how fast the camera eye is moving, units per second |
| `still_time` | seconds since the viewer was last active |
| `feedback` | +1 on the step a like is applied, -1 for a dislike, otherwise 0 |

The new columns go after the existing ones, so the existing columns keep their names and order.

## Names the checks rely on

The checks match these strings exactly. Anything else she does may use any other name, listed in the README.

`behaviour` (persona section 5, plus the actions):

| Name | What it is |
|---|---|
| `hum` | hums or sings under her breath |
| `listen` | head tilted, hearing something off to one side |
| `tidy` | smooths a glove, touches her earring, sets her hair or her bow |
| `practise` | posture reset, breath, a silent scale |
| `feather` | the open hand lifted to something drifting down |
| `drift` | the wistful beat |
| `tire` | a hidden yawn, nearly nodding off |
| `hop`, `jump`, `twirl`, `turn`, `lookback`, `wave`, `peace`, `cheeks`, `armup`, `lean` | the actions, under the names `--act` and `request` accept |

`reaction` (persona section 6):

| Name | What it is |
|---|---|
| `greet` | the greeting when the viewer arrives or returns |
| `startle` | the startle at a rush, up to the end of her recovery |
| `follow` | turning her body to keep facing a viewer who moves round her |
| `glance_back` | letting the viewer pass and looking back over her shoulder instead |
| `guard` | pressing the skirt down and stepping back from a low camera |
| `acknowledge` | the nod or glance before she does what was asked |
| `amused` | gentle amusement at the same request over and over |
| `own_choice` | answering a repeated request with something of her own |
| `liked` | her response to a like |
| `disliked` | her response to a dislike |
