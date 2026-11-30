# Animation commands

Set ThingSpeak field 5 to select a pattern. Patterns 1 through 21 select the
built-in effects normally, using the supplied color and speed fields.

The head also recognizes these commands for each new ThingSpeak entry:

- **401–421:** Select the corresponding effect 1–21 with three random colors.
- **450:** Select a random effect from 1–21 and three random colors.

For these commands, the head sets the effect speed to **50**, regardless of
field 8, and broadcasts the selected effect and colors to the devices. Brightness,
time on, and sleep time are unchanged. The random selection is made once per new
entry, not continuously during the animation. Some effects use built-in colors
instead of the supplied colors; those effects retain their existing palettes.

The head needs updated firmware for these commands. Receivers that already
support effects 1–21 can use the resulting ordinary effect updates without
being reflashed.

## Animation status

The head publishes animation status to the existing status channel, not the
command channel. Field 6 contains the three selected packed RGB colors as
uppercase six-digit hexadecimal values separated by hyphens, for example
`FF0000-00FF00-0000FF`. Field 7 contains the resolved effect number (1–21).
These are the selected colors, not necessarily the actual palette of effects
that use built-in colors. Both fields are written as `0` when the animation
ends, is replaced by a non-effect command, or the head starts.
Each of these writes also includes the head's Wi-Fi RSSI in field 2, device ID
in field 3, and raw battery reading in field 4.

Status writes share the diagnostic upload queue and can be delayed by other
uploads or network errors. The reported end time follows the head power timer
and the remote one-hour animation limit.
