from pathlib import Path
from docx import Document
from docx.shared import Inches,Pt,RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH as A,WD_TAB_ALIGNMENT,WD_TAB_LEADER
from docx.enum.table import WD_TABLE_ALIGNMENT,WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.section import WD_SECTION
from docx.oxml import OxmlElement as El
from docx.oxml.ns import qn
from docx.enum.style import WD_STYLE_TYPE as ST
from docx.opc.constants import RELATIONSHIP_TYPE as RT
from copy import deepcopy
from decimal import Decimal
import csv,json, math
root=Path(__file__).resolve().parent; tmp=root/'assets'
out=root.parent;out.mkdir(exist_ok=True)
bom=json.loads((root/'bom_prices.json').read_text())
hardware_total=sum(Decimal(str(row['unit_usd']))*Decimal(str(row['quantity'])) for row in bom['items'])
combined_total=hardware_total+Decimal('20250.00')
d=Document()

sec=d.sections[0]
sec.page_height=Inches(11);sec.page_width=Inches(8.5)
sec.left_margin=sec.right_margin=sec.top_margin=sec.bottom_margin=Inches(1)
sec.footer_distance=Inches(.50)
def style(name,size,bold=False,space=5,base='Normal',before=0,align=A.LEFT):
 s=d.styles[name] if name in d.styles else d.styles.add_style(name,ST.PARAGRAPH)
 if name!='Normal':s.base_style=d.styles[base]
 s.font.name='Times New Roman';s.font.size=Pt(size);s.font.bold=bold;s.font.italic=False;s.font.color.rgb=RGBColor.from_string('151515')
 rpr=s.element.get_or_add_rPr();ff=rpr.find(qn('w:rFonts'))
 for a in ('asciiTheme','hAnsiTheme','eastAsiaTheme','cstheme'):
  if qn('w:'+a) in ff.attrib: del ff.attrib[qn('w:'+a)]
 for a in ('ascii','hAnsi','eastAsia','cs'):ff.set(qn('w:'+a),'Times New Roman')
 s.paragraph_format.space_before=Pt(before);s.paragraph_format.space_after=Pt(space)
 s.paragraph_format.line_spacing=1.06;s.paragraph_format.alignment=align
 return s
style('Normal',12,space=6)
style('Heading 1',17,True,13);style('Heading 2',13,True,6,before=5)
style('Front Heading',17,True,13)
style('Caption',10.5,False,8,align=A.CENTER)
style('Table Title',10.5,True,4)
style('Cell Text',10.5,space=0);style('TOC Item',11,space=1.5)
style('Bibliography Item',11,space=8)
style('Footer',11,space=0,align=A.CENTER)
for name in ['Heading 1','Heading 2','Front Heading','Table Title']:d.styles[name].paragraph_format.keep_with_next=True
def el(tag,**attrs):
 node=El('w:'+tag)
 for k,v in attrs.items():node.set(qn('w:'+k),str(v))
 return node
def fieldchar(p,typ):
 r=El('w:r'); r.append(el('fldChar',fldCharType=typ));p._p.append(r)
def instr(p,v):
 r=El('w:r');t=El('w:instrText');t.set(qn('xml:space'),'preserve');t.text=v;r.append(t);p._p.append(r)
def p(v='',s=None):return d.add_paragraph(v,s)
def numfmt(sect,fmt,start):
 old=sect._sectPr.find(qn('w:pgNumType'))
 if old is not None:sect._sectPr.remove(old)
 sect._sectPr.append(el('pgNumType',fmt=fmt,start=start))
def footer(sect):
 sect.footer.is_linked_to_previous=False
 par=sect.footer.paragraphs[0];par.style='Footer';par.alignment=A.CENTER
 fieldchar(par,'begin');instr(par,' PAGE ');fieldchar(par,'separate');par.add_run('1');fieldchar(par,'end')
sec.different_first_page_header_footer=True; numfmt(sec,'lowerRoman',1);footer(sec)
def centered(t,sz,above=0,below=8,bold=False):
 a=p();a.alignment=A.CENTER;a.paragraph_format.space_before=Pt(above);a.paragraph_format.space_after=Pt(below)
 r=a.add_run(t);r.font.size=Pt(sz);r.bold=bold;return a
def page():d.add_page_break()
def h1(txt):return p(txt,'Heading 1')
def h2(txt):return p(txt,'Heading 2')
def figure(stem,w,caption):
 a=p();a.alignment=A.CENTER;a.paragraph_format.space_before=Pt(3);a.paragraph_format.space_after=Pt(1);a.paragraph_format.keep_with_next=True
 if stem == 'gauge':
  shape=a.add_run().add_picture(str(tmp/'gauge-full.jpg'),width=Inches(w),height=Inches(w*.71))
  fill=shape._inline.graphic.graphicData.pic.blipFill
  crop=El('a:srcRect');crop.set('t','34500');crop.set('b','12250');fill.insert(1,crop)
  shape._inline.docPr.set('descr','The arm and a dial indicator on an articulated stand sit on the workbench. The indicator probe points left toward the arm.')
 else:
  shape=a.add_run().add_picture(str(tmp/(stem+'.png')),width=Inches(w))
  if stem=='liveRecall-corrected':shape._inline.docPr.set('descr','Live camera crop recall over 100 displayed images with mean recall of 96.31 percent.')
  if stem=='liveRecall-corrected':
   fill=shape._inline.graphic.graphicData.pic.blipFill
   crop=El('a:srcRect');crop.set('b','8000');fill.insert(1,crop)
   shape.height=int(shape.height*.92)
 return p(caption,'Caption')
def table(title,heads,rows,widths,numeric=(),sz=10.5):
 p(title,'Table Title')
 t=d.add_table(rows=1+len(rows),cols=len(heads));t.alignment=WD_TABLE_ALIGNMENT.CENTER;t.autofit=False
 for j,w in enumerate(widths):t.columns[j].width=Inches(w)
 borders=el('tblBorders')
 for side in ('top','bottom','insideH'):borders.append(el(side,val='single',sz='5',color='B8C3C5'))
 t._tbl.tblPr.append(borders)
 mar=el('tblCellMar')
 for n,v in [('top',64),('bottom',64),('start',74),('end',74)]:mar.append(el(n,w=v,type='dxa'))
 t._tbl.tblPr.append(mar)
 for i,row in enumerate([heads]+list(rows)):
  prop=t.rows[i]._tr.get_or_add_trPr();prop.append(el('cantSplit'))
  if i==0:prop.append(el('tblHeader',val='true'))
  for j,x in enumerate(row):
   c=t.cell(i,j);c.width=Inches(widths[j]);c.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
   if i==0:c._tc.get_or_add_tcPr().append(el('shd',fill='DFE8EA'))
   a=c.paragraphs[0];a.style='Cell Text';a.alignment=A.RIGHT if j in numeric else A.LEFT
   a.paragraph_format.line_spacing=1.05
   r=a.add_run(str(x));r.bold=i==0;r.font.size=Pt(sz)
 return t
def equation(v,num):
 a=p();f=a.paragraph_format;f.tab_stops.add_tab_stop(Inches(3.25),WD_TAB_ALIGNMENT.CENTER);f.tab_stops.add_tab_stop(Inches(6.45),WD_TAB_ALIGNMENT.RIGHT)
 a.add_run('\t');r=a.add_run(v);r.italic=True;a.add_run('\t('+str(num)+')')
def link(par,url,label):
 rel=par.part.relate_to(url,RT.HYPERLINK,is_external=True);h=El('w:hyperlink');h.set(qn('r:id'),rel);r=El('w:r');pr=El('w:rPr');pr.append(el('u',val='single'));r.append(pr);t=El('w:t');t.text=label;r.append(t);h.append(r);par._p.append(h)
def ref(n,t,url=None,label=None):
 a=p('', 'Bibliography Item');a.paragraph_format.left_indent=Inches(.32);a.paragraph_format.first_line_indent=Inches(-.32);a.paragraph_format.tab_stops.add_tab_stop(Inches(.32));a.add_run('['+str(n)+']\t'+t)
 if url:link(a,url,label)
def front(t):return p(t,'Front Heading')
# Preliminary pages
centered('Accurate Pick and Place Arm',23,above=90,below=18,bold=True)
centered('Final Report for ECE 445, Senior Design',15)
centered('By',12,above=37)
for n in ['Ian Chan','Nithin Durgam','Michael Talapin']:centered(n,14,below=5)
centered('Project No. 8',13,above=33,below=5)
centered('Teaching Assistant: Abdullah Allawad',13,below=5)
centered('University of Illinois Urbana-Champaign',13,below=5)
centered('Fall 2026',13,below=5)
centered('December 9, 2026',13,above=30)
page();front('Abstract')
p('We built a two-link arm that finds marked chess pieces and moves them between board squares. It completed 97 of 100 moves without a drop, a disturbed neighbor or help from the operator. In about 100 return-position trials with a dial gauge, the largest deviation we reported was within 3 mm. We chose V3 for vision because it labeled 96.72% of squares correctly and processed a board in 41.59 ms on the benchmark processor. V6 reached 99.65% but took 193.98 ms. After we changed how we prepared the training images and retrained V3, it identified 207 of 239 occupied pieces correctly on a common test set, up from 149. Our live test gave 96.31% recall and 95.2% F1, exceeding the 90% recall target. The archived 31-image test gave 84.38% occupied-piece recall for V3.')
page();front('Contents')
toc_data=[
(1,'1. Introduction',1),
(1,'2. Design',2),(2,'2.1 Arm geometry and error budget',2),(2,'2.2 Calibration and motion control',3),(2,'2.3 Electronics and game control',4),(2,'2.4 Image preprocessing and training data',5),(2,'2.5 Vision model development',6),
(1,'3. Design Verification',7),(2,'3.1 End-effector positioning',7),(2,'3.2 Supervisory loop timing',7),(2,'3.3 Vision accuracy and inference time',8),(2,'3.4 V3 retraining and live testing',9),(2,'3.5 Integrated pick-and-place trials',10),
(1,'4. Costs and Schedule',11),(2,'4.1 Parts and labor',11),(2,'4.2 Project schedule',11),
(1,'5. Conclusions',12),(2,'5.1 Accomplishments and remaining tests',12),(2,'5.2 Ethics and broader impacts',12),
(1,'References',13),(1,'Appendix A. Requirements and Verification',14),(1,'Appendix B. Parts Cost Detail',16),(1,'Appendix C. Controller Schematics',18)]
page_map_path=root/'toc_pages.json'
page_map=json.loads(page_map_path.read_text()) if page_map_path.exists() else {}
for i,(lvl,t,pg) in enumerate(toc_data):
 pg=page_map.get(t,pg)
 a=p('','TOC Item')
 a.paragraph_format.left_indent=Inches(.22 if lvl==2 else 0)
 a.paragraph_format.tab_stops.add_tab_stop(Inches(6.42),WD_TAB_ALIGNMENT.RIGHT,WD_TAB_LEADER.DOTS)
 if i==0:fieldchar(a,'begin');instr(a,' TOC \\o "1-2" \\h \\z ');fieldchar(a,'separate')
 rr=a.add_run(t);rr.bold=lvl==1;a.add_run('\t'+str(pg))
 if i==len(toc_data)-1:fieldchar(a,'end')
s=d.add_section(WD_SECTION.NEW_PAGE);s.different_first_page_header_footer=False;numfmt(s,'decimal',1);footer(s)
h1('1. Introduction')
p('We chose a chessboard because it gave us 64 known targets and a simple way to judge a move. The camera had to identify the right piece. The arm then had to lift it past its neighbors and leave it standing on the intended square. A placement error was easy to see, even when the two joint motors appeared to reach their commands [1], [2].')
p('Our selective compliance assembly robot arm (SCARA) uses two rotary joints to reach across the board. A lift lowers the electromagnet onto a piece, and a wrist turns as the links move to preserve the piece’s orientation. Figure 1 shows how we divided the work. The overhead camera and Jetson identify the pieces and choose the move. The STM32 runs the motors and tells the Jetson when the move is complete [3].')
figure('system',6.48,'Figure 1. System interconnects and external power distribution. CAN FD denotes Controller Area Network with Flexible Data-Rate [3], [6].')
p('The external 24 V rail supplies the drives and motor stages. Buck converters provide regulated 5 V and 3.3 V for the controller interfaces, with a common ground reference. The Jetson uses its own power adapter and supplies the camera through USB. The custom PCB accepts the regulated rails, while the Nucleo replacement uses its configured USB and external supplies [3], [6], [17].')
p('We set three high-level requirements (HLRs) at design review. First, the tool had to settle within 3.0 mm of a commanded point in the board plane. Second, the camera had to recognize at least 90% of occupied pieces by type, color and square. Third, the arm had to complete at least 90 of 100 moves. We counted a move only if the intended piece stayed in the gripper during transport and landed upright on the correct square, with no help and no disturbance to a neighbor [2].')
p('The baseline demonstration used predefined transfers. We also wrote game software that checks the human player’s move and uses Stockfish to choose a reply. Testing the camera and arm separately let us tell a mistaken piece label from a motion error.')
page();h1('2. Design');h2('2.1 Arm geometry and error budget')
p('Every pickup starts on a flat board, so we used two joints for horizontal motion and a separate lift for height. We originally proposed planar stepper motors. We switched to two QDD100 brushless actuators so we could command a position and read back the joint angle. Figure 2 shows how the links carry the lift and how the base of a piece fits into a recessed square [1]–[4].')
figure('mechanical',6.44,'Figure 2. Team computer-aided design views of the arm, lift and recessed board square [4].')
p('A small error at the base moves both links. The same angular error at the elbow moves only the outer link. We used Equation (1) to estimate how much those errors could displace the tool. L₀ and L₁ are the link lengths, and δθ₀ and δθ₁ are the joint errors in radians [2].')
equation('eⱼ ≤ (L₀ + L₁)|δθ₀| + L₁|δθ₁|',1)
p('For two 250 mm links and an error of 0.10° (0.001745 rad) at each joint, the joint contribution is at most 1.309 mm. We allowed 0.500 mm for structure and geometry, 1.000 mm for vision localization and 0.100 mm for rounding and commands. That adds up to a calculated design allowance of 2.909 mm; these allocations are not measured component errors. With only 0.091 mm left in the budget, we needed a measurement at the tool itself to check how well the arm returned to a target.')
p('We also had to clear the piece underneath a moving load. In the original design, we commanded the magnet face to 95 mm above the board. Allowing 3 mm of downward error and 41 mm each for the carried and standing pieces left 10 mm of clearance. The later firmware uses a pickup depth for each piece type and raises the lift to its home reference before crossing the board [2], [3].')
h2('2.2 Calibration and motion control')
p('We could teach the arm the center of each square once and then request a square by name. This spared us from estimating its position from camera pixels on every move. It also tied the calibration to the board’s orientation. When we rotated the board on November 30, we measured all 64 positions again [3], [5].')
p('We homed the arm, placed the tool over a square and averaged one second of readings from both joints. For each joint we stored the square reading minus its startup reading. At the next startup, the controller added this offset to the new home reading. Table 1 gives four examples in revolutions of the output shafts [5].')
table('Table 1. Calibrated joint offsets from home on the rotated board [5].',['Square','Base, J0 (rev)','Elbow, J1 (rev)'],[['A1','0.345700','−0.152850'],['D4','0.248661','−0.030510'],['E5','0.230699','−0.012508'],['H8','0.105586','0.046405']],[1.62,2.40,2.45],(1,2))
p('For a move, the controller homes the axes, moves over the source square and lowers the magnet to the pickup depth. It switches the magnet on, raises the lift, crosses the board and lowers the piece into place before switching the magnet off. The game configuration measures depth down from Z home, from 96 mm for a bishop to 112 mm for a pawn. We retained these as provisional settings for each piece type [3].')
p('The lift motor takes 200 full steps per revolution. With 16 microsteps per step and an 8 mm lead screw, the National Electrical Manufacturers Association (NEMA) size 17 lift needs 400 pulses to move 1 mm. At 8,000 pulses per second, its commanded speed is 20 mm/s. The wrist compensates for the link rotations by turning through −(Δθ₀ + Δθ₁). A missed step or a piece slipping on the magnet would change its final angle [3], [6].')
p('We used normally open switches for homing. When a switch closes, its input goes low. The lift firmware waits for the low signal to persist before accepting Z home. After homing we count pulses to track the lift and wrist, so a mechanical stall can go undetected [3], [6].')
h2('2.3 Electronics and game control')
p('We routed the 24 V motor supply on a separate rail outside the printed circuit board (PCB). External buck converters supplied the PCB with regulated 3.3 V at J101 and 5 V at J102. The motor and logic circuits shared a common ground, with motor-current returns routed to the external distribution point. We first built a custom STM32G474RBT6 controller. After its microcontroller was damaged, we prepared a NUCLEO-G474RE replacement that could run the same motion code with a different switch harness. Figure 3 shows the replacement wiring, and Appendix C reproduces the five complete PCB schematic sheets and the Nucleo wiring on the custom PCB [2], [3], [6].')
figure('interfaces',6.45,'Figure 3. Signal paths for the Nucleo controller. Each TMC2240 receives its own step and direction signals. SPI denotes Serial Peripheral Interface [3], [6].')
p('On the Nucleo, an MCP2562FD connects the microcontroller to the differential CAN FD bus. Its transceiver runs at 5 V, and its logic reference is 3.3 V. We assigned drive 2 to the base and drive 1 to the elbow. The bus uses 1 Mbit/s for arbitration and 5 Mbit/s for data. Separate game messages carry a move request, an acknowledgment, completion or a fault [3], [6].')
p('The STM32G474 provides the timers and CAN FD peripheral [12]. The TMC2240 accepts step/direction (STEP/DIR) commands and Serial Peripheral Interface (SPI) configuration, with a 4.5–36 V motor supply range [14]. The 24 V bus therefore lies within its chip-level range, subject to the module’s thermal and current limits. The MCP2562FD separates its 5 V transceiver supply from its 3.3 V logic reference [15]. The QDD100 actuator includes local motor control and position feedback [13]. We retained that feedback after omitting the external AS5048A sensors. Our firmware uses 100 ms reply deadlines and 10/20/10 s J0/J1/Z home deadlines [3]. These are functional safeguards. Independent ±0.05° output-sensing accuracy remains unverified.')
p('Figures 8–12 reproduce the controller, power, motion, peripheral and control sheets. Figure 13 records the replacement Nucleo connections. The off-board TMC2240 and metal-oxide-semiconductor field-effect transistor (MOSFET) modules appear at their interface boundaries. The report documents the external module connections; it does not reproduce the module’s internal transistor circuit [6], [14], [17].')
p('On the Jetson, our Robot Operating System 2 nodes compare the observed board with legal moves and ask Stockfish for a reply. The planner looks up the square and tray positions. The STM32 acknowledges a move before starting it. When it signals completion, the Jetson checks the board again. If a piece is out of place, the game waits and the operator can request another reading using the buttons and organic light-emitting diode (OLED) displays [3].')
p('During bring-up, the lift would home correctly and then refuse to move down. The timer had stopped sending pulses, but its driver still marked the channel as busy. We changed the stop routine to clear that state and added a host test that starts and stops the pulses more than once [6].')
h2('2.4 Image preprocessing and training data')
p('The Intel RealSense D435 views the board from above. Before placing the pieces, we use the 7 × 7 interior intersections and the 31.75 mm square spacing to locate the empty board. The stickers sit above the board, so we project a plane 63 mm above it and warp that view to 768 × 768 pixels. We divide the result into 64 crops of 96 × 96 pixels. With H1 at the upper left on our mount, each crop already has a square address [3], [16].')
p('We kept the entire square in each crop so the model could see both the sticker rim and the board around it. We scaled 8-bit pixels to [0, 1] and converted them to grayscale using weights of 0.299 for red, 0.587 for green and 0.114 for blue. For a nonsquare input, we pad with gray at 0.5 and resize with antialiased bilinear interpolation. Using the same intensity scale for every crop preserves the light and dark cues that distinguish the two teams. Figure 4 shows what the model sees [7].')
figure('crops',6.45,'Figure 4. Grayscale examples of the six piece types and an empty square. Each tile is one held-out camera crop, labeled by its ground truth [7].')
p('In our first V3 run, we had 60 board photographs. To get more examples, we rotated stickers and placed them on plain gray or blurred backgrounds. For retraining, we collected 209 board photos and used actual empty squares as backgrounds. We split the photos in groups taken close together in time, keeping every square from a given photo in the same set. We used 148 photos for training, 30 for validation and 31 for testing [7].')
p('We started retraining with 2,428 real crops. We added 1,928 examples by rotating and scaling stickers on real board backgrounds and another 194 by rotating whole squares. This gave us 325 examples for each piece-and-color combination and 650 empty squares. When we generated a training example, the color branch still saw the original crop. All validation and test crops came from camera images. The grayscale preprocessing at inference stayed the same [7].')
h2('2.5 Vision model development')
p('For each square, we needed to answer two questions. Is it empty, or which of the six pieces does it hold? If it holds a piece, is it black or white? Our convolutional neural network (CNN) has one branch for each task, and only occupied squares contribute to the color loss. Table 2 shows what we changed in each version and where we introduced the open-source You Only Look Once (YOLO) classifier [7]–[9].')
table('Table 2. Vision model changes and their purpose [7]–[9].',['Version','Parameters','Change from the preceding design'],[
['V1','49,768','Two convolution stages in each piece branch. One branch uses max pooling and the other average pooling. A linear head combines their features.'],
['V2','34,316','Three stages with 7, 14 and 14 channels. The extra pooling stage reduces the flattened feature size and the number of parameters.'],
['V3','523,212','Adds a 128-unit hidden layer with rectified linear activation so the classifier can combine features nonlinearly.'],
['V4','523,268','Inserts a seven-unit hidden layer after the 128-unit layer to test a narrower representation before the final class scores.'],
['V5','1,447,852','Uses the YOLOv8n-cls architecture for piece type and a separate small color branch. Trains the classifier from scratch on team crops.'],
['V6','1,447,852','Combines the trained V5 piece branch and the trained V3 color branch. This composition requires zero additional training epochs.']],[.63,1.02,4.83],(1,),10.5)
p('V3 reads each crop through two piece branches. Max pooling keeps the strongest local response, while average pooling summarizes the same neighborhood. Each branch produces fourteen 12 × 12 feature maps. We combine their 4,032 features in a 128-unit hidden layer and compute seven class scores. A smaller branch reads the same crop to predict color [8].')
p('We used YOLO as a benchmark for our own piece classifier. Since we already knew the square boundaries, we trained the YOLOv8n classification model on the same labeled square crops. We repeated each grayscale channel three times to match its input. For V6, we paired that trained piece classifier with V3’s color branch [7]–[9].')
page();h1('3. Design Verification');h2('3.1 End-effector positioning')
p('We used a dial gauge at the end-effector electromagnet to check how closely the pickup point returned to the same position. Figure 5 shows the gauge on its adjustable stand beside the arm. Over about 100 trials, the largest deviation we reported was within 3 mm [6], [10].')
figure('gauge',4.5,'Figure 5. Our dial-gauge setup. The gauge is mounted separately from the robot, with its probe pointing toward the arm [10].')
p('The gauge reads displacement along its probe. Our first requirement specifies radial error in the board plane, given by Equation (2), where Δx and Δy are offsets from the commanded square center [2].')
equation('eᵣ = √[(Δx)² + (Δy)²]',2)
p('The gauge measures the combined physical error at the pickup point, including control and mechanical effects. It is our positioning test. The separate 0.10 mm numerical allocation concerns rounding and coordinate calculations, which were not isolated by this experiment [2], [10].')
p('The readings describe repeatability in the tested direction. Checking the 3.0 mm radial limit across the board would also require paired offsets from known centers at the edges, corners and center, under load and from both approach directions [2].')
h2('3.2 Supervisory loop timing')
p('We printed timestamps at the start and end of the STM32 main loop for 500 iterations. Each pair tells us how long that iteration took. Our 50 Hz requirement allows at most 20 ms between consecutive completed supervisory updates [2], [10].')
p('Subtracting consecutive end timestamps would give 499 intervals, including any wait between iterations, if each loop completed one update. We do not have the longest interval from that log. The supplied illustration uses a 50 Hz reference [10].')
h2('3.3 Vision accuracy and inference time')
p('We tested V3, V4 and V6 on the same 31 held-out photos. Table 3 shows two views of those predictions. For all-square accuracy, correctly identifying an empty square counts. For HLR-2 recall, we count only occupied pieces and require the type, color and square to match. The set contained 1,984 squares, including 384 occupied ones [2], [7].')
table('Table 3. Held-out recognition and median inference time per 64-square board [7].',['Measure','V3','V4','V6'],[
['Correct square labels / 1,984','1,919','1,926','1,977'],['All-square accuracy','96.72%','97.08%','99.65%'],['Correct occupied pieces / 384','324','328','379'],['Occupied-piece recall (HLR-2)','84.38%','85.42%','98.70%'],['Piece-class macro-F1','87.39%','88.53%','99.41%'],['Mac CPU median (ms)','41.59','41.04','193.98'],['Mac GPU median (ms)','16.09','16.64','16.91']],[2.95,1.17,1.17,1.18],(1,2,3))
p('V3 correctly labeled 96.72% of all squares, within 2.9 percentage points of V6. Both models recognized color on 381 of 384 occupied squares. Piece type accounted for most of the remaining difference. On the full held-out set, V3 correctly identified the type and color of 324 pieces (84.38% recall), and V6 identified 379 (98.70%) [7].')

p('Speed was the reason we kept V3. After five warmup batches, we timed 30 batches of 64 crops on the benchmark Mac. The median on the central processing unit (CPU) was 41.59 ms with V3 and 193.98 ms with V6, a 4.66-fold speedup. On the graphics processing unit (GPU), the difference narrowed to 0.82 ms. These timings cover preprocessing, inference and decoding after the crops are in memory. Camera capture, board localization and cropping add time on the robot [7], [10].')
h2('3.4 V3 retraining and live testing')
p('To see what changed after retraining, we ran both V3 checkpoints on the same 26 held-out photos. We excluded five photos from the 31-image benchmark because the earlier model had used them for training or validation. That left 1,664 squares, including 239 occupied ones. Table 4 shows the comparison [7].')
retraining_table=table('Table 4. V3 before and after retraining on identical held-out inputs [7].',['Measure','Earlier V3','Retrained V3'],[['Pieces correct by type, color and square','149 of 239','207 of 239'],['Occupied-piece recall','62.34%','86.61%'],['Piece-class macro-F1','59.53%','82.92%']],[3.27,1.60,1.60],(1,2))
for row in retraining_table.rows[:-1]:
 for cell in row.cells:
  for par in cell.paragraphs:par.paragraph_format.keep_with_next=True
p('With the updated training images, V3 recognized 58 more pieces correctly. Recall rose by 24.27 percentage points. Macro-F1, which gives each of the six piece types and the empty class equal weight, rose by 23.38 points. The update combined more board photos, balanced classes and more realistic sticker backgrounds, so the gain reflects all three changes [7].')
p('We evaluated the retrained V3 using 1,000 trials from recorded board runs. The Jetson saved camera frames, square crops and metadata in ZIP archives. We labeled the captured inputs by hand to create the ground truth, then ran the model on the saved images. We compared each predicted label with its manual reference. For HLR-2, a correct identification required the piece type, color and square to match. A missing or incorrect identification counted as a false negative [2], [3], [10]. Our team reported 96.31% recall and 95.2% F1. Recall exceeded the 90% HLR-2 threshold by 6.31 percentage points. Figure 6 shows recall for 100 camera images.')
p('Using F1 = 2PR/(P + R), we obtain P = F1R/(2R − F1). Substituting 0.952 and 0.9631 gives an implied precision of 94.12%, assuming both metrics describe the same pooled predictions.')
figure('liveRecall-corrected',5.7,'Figure 6. Recall on images cropped from the live camera feed. The plotted 100 images have a mean recall of 96.31% [10].')
h2('3.5 Integrated pick-and-place trials')
p('We ran 100 predefined moves with all six piece types, both colors and destinations near the arm, in the middle of the board and at the far side. We scored the whole move. The arm had to pick up the intended piece, clear its neighbors, hold onto it and release it upright on the correct square without anyone helping [2], [10].')
p('The arm completed 97 of the 100 moves (Figure 7), seven successful moves above the HLR-3 target of 90. We traced the unsuccessful placements to positions in the lookup table and rehomed the affected part of the arm [10].')
figure('placement',5.95,'Figure 7. The arm placed the piece correctly in 97 trials. Three attempts missed at least one transfer criterion [10].')
p('We checked the same sequence in software on both controller configurations. The host tests passed for acknowledgments, step interrupts, pickup, release, return to home and device faults. That let us check how the firmware handled a fault without deliberately interrupting a physical transfer [3].')
p('We checked the supply rails under load with an oscilloscope and found them within ±1% of nominal. This was inside our ±5% voltage tolerance. We also observed zero CAN message errors over one game. For the buttons and rotary input, we missed three detections in 100 trials, giving 97% detection. We did not measure input latency separately [10].')
p('We omitted the external joint encoders because they added complexity, using actuator feedback and mechanical home switches for the final controller. We did not separately test the magnet driver’s current, switching voltage or temperature [10].')
p('Appendix A summarizes these results alongside the subsystem requirements. The game software also supports captures, promotion and checking the board after a move. The physical acceptance test scored individual transfers [1]–[3].')
page();h1('4. Costs and Schedule');h2('4.1 Parts and labor')
p('Table 5 combines team costs, retained design estimates and vendor prices. The $230 Jetson was bought at Micro Center in summer 2026 and reused for this project. Appendix B records the price sources and allowances [2], [10].')
table('Table 5. Cost basis for one project prototype [2], [10].',['Item','Basis','Amount (USD)'],[
['Hardware and development','Mixed cost basis, Appendix B',f'${hardware_total:,.2f}'],['Ian Chan','135 h × $20/h × 2.5','$6,750.00'],['Nithin Durgam','135 h × $20/h × 2.5','$6,750.00'],['Michael Talapin','135 h × $20/h × 2.5','$6,750.00'],['Combined estimate','Labor plus hardware and development',f'${combined_total:,.2f}']],[1.64,3.29,1.54],(2,))
p(f'We estimated 135 hours per person at 15 hours per week from October 1 through December 2. At $20/h with the course multiplier of 2.5, labor is $20,250.00. Including hardware gives ${combined_total:,.2f}. This resource estimate includes reused equipment [2], [10].')
h2('4.2 Project schedule')
p('Table 6 adapts the weekly plan from our design document. Ian led PCB and breadboard work, Michael all mechanical work, and Nithin vision and Jetson integration. Ian and Nithin shared firmware development throughout [2], [10].')
schedule_table=table('Table 6. Weekly plan by team member, adapted to the final division of work [2], [10].',['Week','Ian','Michael','Nithin'],[
['Oct 5–11','Power, GPIO and encoder bench tests','Piece and Z geometry','Move provider and logging'],
['Oct 12–18','Electrical bench tests and PCB review','Mechanical geometry and assembly preparation','CAN FD commands and status'],
['Oct 19–25','PCB bring-up and interface tests','Arm, lift, pieces and camera mount','Camera calibration and coordinates'],
['Oct 26–Nov 1','Sensing and magnet tests','Loaded joints, lift and clearance','Motion states and OLED status'],
['Nov 2–8','Timing and fault tests','Deflection and pickup tolerance','Baseline software verification'],
['Nov 9–15','Power, CAN and UI integration','Motion paths and guarding','Vision-to-motion integration'],
['Nov 16–22','Electrical performance logs','100-attempt test with team','Recall and placement analysis'],
['Nov 23–29','Electrical fixes and evidence','Mechanical fixes and rehearsal','Baseline freeze and demo logs'],
['Nov 30','Demo and electrical report','Demo and mechanical report','Demo and software results']
],[.76,1.86,1.90,1.95],(),10.0)
for margin in schedule_table._tbl.tblPr.xpath('./w:tblCellMar/w:top | ./w:tblCellMar/w:bottom'):
 margin.set(qn('w:w'),'25')
p('Actual calibration continued through November 30, followed by tray poses on December 1 and the model comparison on December 2 [3], [5]–[7].')
page();h1('5. Conclusions');h2('5.1 Accomplishments and remaining tests')
p('Our main demonstration was a physical one. The arm picked up the intended piece, carried it past its neighbors and placed it upright in 97 of 100 moves. The dial gauge also gave us a repeatable way to check the arm at the bench. A useful follow-up would be to measure both horizontal offsets from several known square centers, especially at the far edge where a small joint error moves the tool farther [2], [6], [10].')
p('We kept V3 because its square accuracy was close to V6’s and it took about one-fifth as long on the benchmark CPU. The reported 96.31% live recall met HLR-2 after retraining. Retraining also made a measurable difference on the same archived images. It correctly identified 58 more of the 239 occupied pieces. We could make the live test easier to reproduce by saving each frame with its reference board position and predicted labels [7], [10].')
p('The combined input test missed 3/100 events. It establishes 97% detection, while the original 100 ms latency and 1% false-count criteria require separate measurements. A single-axis gauge reading cannot bound orthogonal error: for example, 3 mm on each axis gives 4.243 mm radially. The commanded Z increment is 1/400 = 0.0025 mm per pulse, but the displacement from a missed step or mechanical slip remains unmeasured. The maximum completed-update interval was not retained, so the 500-loop record cannot conclusively establish the 20 ms deadline.')
p('A next controller could add Z and wrist encoders to detect following error, or evaluate the TMC2240’s StallGuard load detection with the actual mechanism [14]. A revised PCB could integrate buck conversion and protection after measuring load and switching transients. V6 is another option for the Jetson GPU: on the Mac GPU it added only 0.82 ms median inference time while the archived occupied-piece recall rose from 84.38% to 98.70%. The Jetson GPU implementation needs its own latency and accuracy benchmark before adopting that tradeoff [7].')
h2('5.2 Ethics and broader impacts')
p('The player has to reach into the same board space as the arm. We wanted predictable behavior when either the camera or a motor reported a problem. A board mismatch pauses the game. If a drive faults during a lift, the controller stops motion and keeps the magnet in its current state so that stopping does not release the piece. These decisions follow the IEEE Code of Ethics’ emphasis on protecting the people who use a design and reporting its limits honestly [3], [11].')
p('The chessboard also gave us an inexpensive, reusable fixture for testing small-part handling. We could rotate it and recalibrate the squares, or replace the controller and keep the same arm. A different payload or a workspace shared with other people would change the clearance and guarding we would need to test.')
page();h1('References')
ref(1,'I. Chan, N. Durgam, and M. Talapin, “Accurate Pick and Place Arm,” project proposal, ECE 445, University of Illinois Urbana-Champaign, Sept. 18, 2026, secs. 1.2–1.4.')
ref(2,'I. Chan, N. Durgam, and M. Talapin, “Accurate Pick and Place Arm,” design document, ECE 445, University of Illinois Urbana-Champaign, Oct. 2, 2026, secs. 1.4, 2.3–2.7, and 3, Tables 1–4 and 7–9.')
ref(3,'ECE 445 Team 8, “SCARA chess game and motion firmware,” project repository, scara-chess-main, rev. 915c713, 2026. See the game and vision READMEs, arm.yaml, and the chess_game_rbt6 host test suite.')
ref(4,'ECE 445 Team 8, “Images for presentation V1,” mechanical CAD assembly and piece drawings, pp. 2–5, Fall 2026.')
ref(5,'ECE 445 Team 8, “Square and slot calibration,” measured position tables and session records, Nov. 24, Nov. 30, and Dec. 1, 2026. Rotated-board square map, session 20261130T194206Z-77fd4f39.')
ref(6,'ECE 445 Team 8, “Presentation context handoff” and “NUCLEO-G474RE wiring handoff,” internal engineering records, Nov. 29 and Dec. 1, 2026. See also the SCARA Controller schematic, rev. C2, sheets 2–3, Nov. 1, 2026, and the revision C.2 wiring guide.')
ref(7,'ECE 445 Team 8, “Board recognition benchmarks,” benchmark_blocks5_200 and benchmark_209_blocks5_650, Dec. 1–2, 2026. Archived V3 checkpoints, capture group lists, test predictions, data summaries and timing tables. Paired replay, Dec. 3, 2026.')
ref(8,'ECE 445 Team 8, “Custom sticker CNN,” architecture definitions, grayscale transforms, and V5/V6 model documentation, SCARA vision laboratory, Fall 2026.')
ref(9,'Ultralytics, “YOLOv8-cls model configuration,” Ultralytics, ver. 8.3.0, 2024. [Online]. Available: ','https://github.com/ultralytics/ultralytics/blob/v8.3.0/ultralytics/cfg/models/v8/yolov8-cls.yaml','https://github.com/ultralytics/ultralytics/blob/v8.3.0/ultralytics/cfg/models/v8/yolov8-cls.yaml (accessed Dec. 9, 2026).')
ref(10,'ECE 445 Team 8, “Final verification results,” team accounts of arm, loop, placement and live vision tests, placement tally, illustrative graphics, dial-gauge setup photograph (IMG_1537), team responsibilities, labor estimates, manual vision-labeling procedure, electrical bench results and final cost clarifications, Dec. 3–9, 2026.')
ref(11,'IEEE, “IEEE Code of Ethics,” June 2020, sec. I, items 1 and 5. [Online]. Available: ','https://www.ieee.org/about/corporate/governance/p7-8.html','https://www.ieee.org/about/corporate/governance/p7-8.html (accessed Dec. 9, 2026).')
ref(12,'STMicroelectronics, “STM32G474xB/xC/xE,” DS12288, rev. 6, Nov. 2021.'+' [Online]. Available: ','https://www.st.com/resource/en/datasheet/stm32g474cb.pdf','https://www.st.com/resource/en/datasheet/stm32g474cb.pdf'+' (accessed Dec. 9, 2026).')
ref(13,'mjbots, “qdd100 beta 3 servo,” product documentation.'+' [Online]. Available: ','https://mjbots.com/products/qdd100-beta-3','https://mjbots.com/products/qdd100-beta-3'+' (accessed Dec. 9, 2026).')
ref(14,'Analog Devices, “TMC2240,” rev. 2, Nov. 2023.'+' [Online]. Available: ','https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2240_datasheet.pdf','https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2240_datasheet.pdf'+' (accessed Dec. 9, 2026).')
ref(15,'Microchip Technology, “MCP2561/2FD High-Speed CAN Flexible Data Rate Transceiver,” DS20005284.'+' [Online]. Available: ','https://ww1.microchip.com/downloads/aemDocuments/documents/APID/ProductDocuments/DataSheets/MCP2561-2FD-High-Speed-CAN-Flexible-Data-Rate-Transceiver-DS20005284.pdf','https://ww1.microchip.com/downloads/aemDocuments/documents/APID/ProductDocuments/DataSheets/MCP2561-2FD-High-Speed-CAN-Flexible-Data-Rate-Transceiver-DS20005284.pdf'+' (accessed Dec. 9, 2026).')
ref(16,'RealSense, “D400 Series Product Family Datasheet,” rev. 021, Oct. 2025.'+' [Online]. Available: ','https://dev.realsenseai.com/docs/realsense-stereo-series-product-family-datasheet/','https://dev.realsenseai.com/docs/realsense-stereo-series-product-family-datasheet/'+' (accessed Dec. 9, 2026).')
ref(17,'STMicroelectronics, “STM32G4 Nucleo-64 boards (MB1367),” UM2505, rev. 7, May 2026.'+' [Online]. Available: ','https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf','https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf'+' (accessed Dec. 9, 2026).')
ref(19,'DigiKey, “STM32G474RBT6,” quantity-one USD listing, $7.83. [Online]. Available: ','https://www.digikey.com/es/products/detail/stmicroelectronics/STM32G474RBT6/10326727','https://www.digikey.com/es/products/detail/stmicroelectronics/STM32G474RBT6/10326727 (accessed Dec. 9, 2026).')
ref(20,'DigiKey, “NUCLEO-G474RE,” quantity-one listing, $20.13. [Online]. Available: ','https://www.digikey.com/en/products/detail/stmicroelectronics/NUCLEO-G474RE/10231585','https://www.digikey.com/en/products/detail/stmicroelectronics/NUCLEO-G474RE/10231585 (accessed Dec. 9, 2026).')
ref(21,'DigiKey, “MCP2562FD-E/P,” quantity-one listing, $1.38. [Online]. Available: ','https://www.digikey.com/en/products/detail/microchip-technology/MCP2562FD-E-P/4842807','https://www.digikey.com/en/products/detail/microchip-technology/MCP2562FD-E-P/4842807 (accessed Dec. 9, 2026).')
ref(22,'BIGTREETECH, “TMC2240 V1.0,” one-module sale price, $12.95. [Online]. Available: ','https://biqu.equipment/products/bigtreetech-tmc2240-v1-0','https://biqu.equipment/products/bigtreetech-tmc2240-v1-0 (accessed Dec. 9, 2026).')
ref(23,'mjbots, “Accessories,” fdcanusb listing, $89.00. [Online]. Available: ','https://mjbots.com/collections/accessories','https://mjbots.com/collections/accessories (accessed Dec. 9, 2026).')
ref(24,'Adafruit Industries, “MOSFET Driver,” product 5648, quantity-one price, $3.95. [Online]. Available: ','https://www.adafruit.com/product/5648','https://www.adafruit.com/product/5648 (accessed Dec. 9, 2026).')
ref(25,'RealSense, “RealSense Store,” D435 camera listing, $375.00. [Online]. Available: ','https://store.realsenseai.com/','https://store.realsenseai.com/ (accessed Dec. 9, 2026).')
ref(26,'Maker Advisor, “LM2577/LM2596 Step Down Buck Converter,” Amazon six-pack price record, $10.99, updated July 14, 2026. [Online]. Available: ','https://makeradvisor.com/tools/lm2577lm2596-step-down-buck-converter/','https://makeradvisor.com/tools/lm2577lm2596-step-down-buck-converter/ (accessed Dec. 9, 2026).')
page();h1('Appendix A. Requirements and Verification')
p('Tables 7 and 8 compare the design-review criteria with the measurements and tests available for the final prototype [2], [3], [5]–[7], [10].')
table('Table 7. Mechanical and system verification. Recorded outcomes and completion procedures [2], [3], [10].',['Requirement','Procedure and acceptance','Recorded result or quantitative gap'],[
['HLR-1. Radial error ≤3 mm.','At nine targets spanning corners, edges and center, test three repeats from each of two directions with maximum payload. Measure independent x/y offsets and reference uncertainty. Require radial error plus uncertainty ≤3 mm for every move.','About 100 returns measured by dial gauge at the electromagnet, reported within 3 mm. Orthogonal displacement, per-target readings and gauge uncertainty were not retained. The test supports the observed return deviation in the probe direction.'],
['HLR-2. Recall ≥90%.','Manually label type, color and square for each recorded trial. Replay the frozen V3 checkpoint. Count correct occupied pieces as TP and missed/misidentified ones as FN. Require TP/(TP+FN) ≥0.90.','1,000 trials reported, recall 96.31% and F1 95.2%. Ground truth labeled by hand. The original TP/FN totals, averaging convention and frozen checkpoint identifier were not retained with the reported summary.'],
['HLR-3. At least 90/100 moves.','Use 100 predefined moves across six types, two colors and near/central/far locations. A success requires pickup, clean transit and upright unassisted release in the intended square.','97/100 successful. Three failures traced to lookup-table poses. Affected part rehomed. Post-correction tally is unrecorded.'],
['Joint error ±0.10°, backlash <0.10°.','At five positions per joint, approach from each direction and repeat three times. Compare output angles to an independent reference. For backlash, measure tangential reversal at known radius.','An independent loaded output-angle and backlash series was not collected. End-effector testing checks the combined mechanism but does not isolate these quantities.'],
['Camera drift ≤0.5 mm and ≤0.10°.','Measure mount pose before/after 50 representative cycles using an indicator and angular reference. Compare translation and rotation to limits.','Fixed mount and board lock implemented. Translation and rotation drift were not independently measured.'],
['Z travel ≥60 mm, error ≤3 mm, clearance ≥10 mm.','Measure five loaded heights, three repeats from both directions. Test the tallest carried piece above the tallest standing piece along the complete path.','70 mm out/back observed, clearance reported 10 mm. Loaded Z-height error and test-piece heights were not recorded separately.'],
['Pickup offset 3 mm, compliance ≥8 mm.','Offset magnet 3 mm radially in representative directions, test pickup/release and measure compliance stroke.','Integrated moves demonstrate pickup. Deliberate offset tolerance and compliance stroke were not independently measured.']
],[1.51,2.52,2.44],(),9.8)
page()
table('Table 8. Electrical and software verification [2], [3], [10].',['Requirement','Procedure and acceptance','Recorded result or quantitative gap'],[
['Rails ±5% at 24 V/10 A, 5 V/2 A, 3.3 V/1 A.','Measure 0/25/50/75/100% load points, ten minutes at full load and during motor/magnet switching. Log scope settings, currents, extrema and temperatures.','Reported ±1% under load, inside voltage limits. Test currents and observation duration were not retained, so rated full-load operation is not established.'],
['50 magnet cycles within device limits.','Run 50 loaded on/off cycles. Measure energized current, peak switch voltage and temperature against module ratings.','No dedicated current, switching-voltage, temperature or 50-cycle electrical test was performed. Pickup and release were exercised during integrated transfers.'],
['CAN loss ≤1% at 1/5 Mbit/s.','During motion/switching, match ≥1,000 unique messages by sequence. Count invalid/missing messages after 100 ms, duplicates and bus errors separately.','Zero observed errors over one game. Frame count, game duration and sequence-based application-loss tally were not retained. Zero observed bus errors does not quantify packet loss.'],
['External sensing ±0.05°.','Original test needs an independent ≤0.01° reference. Final functional checks use drive feedback within 100 ms and homing within 10/20/10 s for J0/J1/Z.','AS5048A omitted for complexity. Feedback and home switches remain. Functional host checks pass. Independent ±0.05° sensing accuracy remains unverified.'],
['Startup valid before Ready.','Power-cycle from ten initial poses. Require valid references and inhibit Ready on switch/drive failure.','Homing physically observed and fault paths host-tested. A ten-cycle hardware tally was not collected.'],
['≥50 Hz, ≤0.10 mm numerical error and settling gate.','Log consecutive completed update times at ten workspace targets. Compare forward-kinematic commands with targets. Require ≤20 ms, ≤0.10 mm and joint errors ≤0.05° for three valid updates.','500 loop start/end trials. A 50 Hz per-joint command schedule is configured. The maximum completed-update gap, isolated numerical error and settling trace are unavailable.'],
['UI ≤100 ms, rotary false counts ≤1%.','Time 20 presses per button from electrical edge to firmware response. Compare ≥1,000 rotary counts with a reference.','Combined input test missed 3/100 events (3%). Latency and rotary false counts were not measured separately.'],
['Invalid state/fault inhibits next motion.','Inject illegal board state, missing drive feedback and terminal faults. Require no next transfer, fault display and preserved magnet state during a held load.','Host tests exercise the game and motion fault paths. No physical fault-injection tally was collected.']
],[1.51,2.52,2.44],(),9.8)
page();h1('Appendix B. Parts Cost Detail')
p('Table 9 combines reported costs, design estimates, vendor listings and allowances for the final build and PCB development. Taxes, shipping and import surcharges are excluded [2], [10].')
parts=[[row['description'],row['part_vendor'],str(row['quantity']),f"{Decimal(str(row['unit_usd'])):.2f}",f"{Decimal(str(row['unit_usd']))*Decimal(str(row['quantity'])):.2f}"] for row in bom['items']]
parts.append(['Estimated total','','','',f'{hardware_total:,.2f}'])
table('Table 9. Hardware and development cost estimate in USD [2], [10].',['Part / description','Part number / vendor','Qty','Unit price','Extended cost'],parts,[1.43,2.29,.45,1.12,1.18],(2,3,4),9.4)
p('The Jetson uses its $230 Micro Center purchase price from summer 2026. The borrowed 24 V supply has no project charge; its replacement retail value is excluded. The PCB lot and STM32 chip are development costs alongside the replacement Nucleo.')
p('The $15 per NEMA 14 motor is an allowance, not a verified Amazon quote. Earlier records describe a NEMA 17 lift, so this allowance does not identify the installed motor or establish compatibility. The buck line uses a published $10.99 Amazon six-pack price, with two modules needed [26]. Installed converter models are undocumented.')
p('The team’s $50 materials allowance covers mechanical materials, home switches, wiring, connectors and power accessories without separate duplicate charges. QDD actuators, magnet, displays, inputs and PCB fabrication retain design-budget values [2], [10].')

s=d.add_section(WD_SECTION.NEW_PAGE)
s.orientation=1
s.page_width=Inches(16.54);s.page_height=Inches(11.69)
s.different_first_page_header_footer=False
s.footer.is_linked_to_previous=True
pg=s._sectPr.find(qn('w:pgNumType'))
if pg is not None:s._sectPr.remove(pg)
h1('Appendix C. Controller Schematics')
for index,title in enumerate(['MCU and top-level connections','External regulated power inputs','TMC2240, CAN and magnet control','Displays, encoders and reference inputs','Buttons, rotary input and lighting interface'],1):
 if index>1:page()
 figure('schematic-'+str(index),12.3,'Figure '+str(7+index)+'. '+title+'. Complete original PCB sheet '+str(index)+' of 5 [6].')
page()
figure('nucleo_wiring',12.3,'Figure 13. Final Nucleo wiring summary. The original PCB and replacement harness use different switch mappings [3], [6], [17].')
p('The module drawings describe external connections. Internal MOSFET and buck circuitry require vendor schematics for the exact installed modules. The 24 V distribution remains external to the controller.')
# Apply page breaks directly to following paragraphs to avoid empty pages.
from docx.text.paragraph import Paragraph
for para_node in list(d.paragraphs):
 if len(para_node._p.xpath('./w:r/w:br[@w:type="page"]'))==1 and not para_node.text.strip():
  nxt=para_node._p.getnext()
  if nxt is not None and nxt.tag==qn('w:p'):
   Paragraph(nxt,d._body).paragraph_format.page_break_before=True
   para_node._p.getparent().remove(para_node._p)

import re
from collections import OrderedDict
citation_pattern=re.compile(r'\[(\d+)\](?:[–-]\[(\d+)\])?')
reference_paragraphs=[p for p in d.paragraphs if p.style.name=='Bibliography Item']
reference_nodes={int(re.match(r'\[(\d+)\]',p.text)[1]):p._p for p in reference_paragraphs}
reference_ids={id(p._p) for p in reference_paragraphs}
order=OrderedDict()
for node in d._element.body:
 if node in reference_nodes.values():continue
 for text_node in node.iter(qn('w:t')):
  for match in citation_pattern.finditer(text_node.text or ''):
   first=int(match[1]);last=int(match[2] or first)
   for number in range(first,last+1):
    if number in reference_nodes and number not in order:order[number]=len(order)+1
for number in reference_nodes:
 if number not in order:order[number]=len(order)+1
def replace_citation(match):
 first=int(match[1]);last=int(match[2] or first)
 if first not in order:return match[0]
 return ', '.join('['+str(order[n])+']' for n in range(first,last+1))
for node in d._element.body:
 if node in reference_nodes.values():continue
 for text_node in node.iter(qn('w:t')):
  if text_node.text:text_node.text=citation_pattern.sub(replace_citation,text_node.text)
insertion=d._element.body.index(reference_paragraphs[0]._p)
for node in reference_nodes.values():d._element.body.remove(node)
for old_number,new_number in order.items():
 node=reference_nodes[old_number]
 first_text=next(node.iter(qn('w:t')))
 first_text.text=re.sub(r'^\[\d+\]','['+str(new_number)+']',first_text.text)
 d._element.body.insert(insertion,node);insertion+=1

d.settings.element.append(el('updateFields',val='true'))
d.core_properties.title='Accurate Pick and Place Arm'
d.core_properties.author='Ian Chan, Nithin Durgam, and Michael Talapin'
d.save(out/'ECE445_Final_Report.docx')
