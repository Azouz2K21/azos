// The one list of wires. Holes: "a12" = long board; "F+"/"F-" far strips (beside row a), "N+"/"N-" near strips (beside row j);
// "S4" = small board, hole 4 from the left, same group as the LCD; "JOY:SW" = joystick pin.
export const NANO_L = ['D13','3V3','REF','A0','A1','A2','A3','A4','A5','A6','A7','5V','RST','GND','VIN'];   // column c, rows 1-15
export const NANO_R = ['D12','D11','D10','D9','D8','D7','D6','D5','D4','D3','D2','GND','RST','RX0','TX1'];  // column g, rows 1-15
export const LCD = ['VSS','VDD','V0','RS','RW','E','D0','D1','D2','D3','D4','D5','D6','D7','A','K'];         // small board 1-16
export const JOY = ['GND','+5V','VRx','VRy','SW'];
const R='#d92525', B='#22262c', O='#e07b00', G='#1d9a4a', Y='#d9b400', U='#1f6fd0', V='#8a45c9', W='#e9edf2', T='#0f9aa0', P='#e0559a';
// step, name, from, to, colour, strip hole numbers (counted from the row 1 end) used for drawing
export const WIRES = [
 [2,'5V to the far red strip','a12','F+',R,[,10]],
 [2,'GND to the far blue strip','a14','F-',B,[,12]],
 [2,'Red strip to red strip','F+','N+',R,[25,25]],
 [2,'GND to the near blue strip','j12','N-',B,[,10]],
 [3,'Joystick GND','JOY:GND','F-',B,[,24]],
 [3,'Joystick +5V','JOY:+5V','F+',R,[,23]],
 [3,'Joystick VRx to A0','JOY:VRx','a4',G],
 [3,'Joystick VRy to A1','JOY:VRy','a5',Y],
 [3,'Joystick SW to D2','JOY:SW','j11',O],
 [4,'Off button to D3','j20','j10',V],
 [4,'Off button to GND','a22','F-',B,[,18]],
 [5,'Knob, outer leg to 5V','a26','F+',R,[,21]],
 [5,'Knob, outer leg to GND','a28','F-',B,[,22]],
 [6,'LCD 1 to GND','S1','N-',B,[,14]],
 [6,'LCD 2 to 5V','S2','N+',R,[,13]],
 [6,'LCD 3 to the knob','S3','e27',T],
 [6,'LCD 5 to GND','S5','N-',B,[,12]],
 [6,'LCD 16 to GND','S16','N-',B,[,2]],
 [6,'LCD 15 to the resistor','S15','h17',P],
 [7,'LCD 4 to D7','S4','j6',U],
 [7,'LCD 6 to D8','S6','j5',G],
 [7,'LCD 11 to D9','S11','j4',Y],
 [7,'LCD 12 to D10','S12','j3',O],
 [7,'LCD 13 to D11','S13','j2',V],
 [7,'LCD 14 to D12','S14','j1',W],
 [8,'Buzzer + to D4','j24','j9',O],
 [8,'Buzzer – to GND','j27','N-',B,[,23]],
];
export const RESISTOR = [6,'220 resistor','j17','N+',19];
export const BUTTON = ['e20','f20','e22','f22'];
export const BUZZER = ['g24','g27'];   // + and -
export const KNOB = ['d26','b27','d28'];
