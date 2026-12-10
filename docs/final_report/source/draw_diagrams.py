"""Render final custom-PCB system, interfaces and wiring as vector PDF assets."""
from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor

OUT = Path(__file__).resolve().parent/"assets"
INK = HexColor("#193b4a")
POWER = HexColor("#ae442e")
def box(c,x,y,w,h,title,detail=""):
    c.setStrokeColor(INK);c.setFillColor(HexColor("#f1f5f6"))
    c.roundRect(x,y,w,h,5,fill=1)
    c.setFillColor(INK);c.setFont("Helvetica-Bold",11);c.drawCentredString(x+w/2,y+h*.62,title)
    c.setFont("Helvetica",9);c.drawCentredString(x+w/2,y+h*.25,detail)
def arrow(c,x,y,xx,yy,power=False):
    import math
    c.setStrokeColor(POWER if power else INK);c.setLineWidth(1.1)
    c.line(x,y,xx,yy)
    a=math.atan2(yy-y,xx-x)
    c.line(xx,yy,xx-7*math.cos(a-.4),yy-7*math.sin(a-.4))
    c.line(xx,yy,xx-7*math.cos(a+.4),yy-7*math.sin(a+.4))
def build():
    OUT.mkdir(exist_ok=True)
    c=canvas.Canvas(str(OUT/"system.pdf"),pagesize=(800,355))
    box(c,10,270,160,55,"D435 camera","Overhead board image")
    box(c,265,270,200,55,"Jetson Orin Nano","Vision, rules and planning")
    box(c,570,270,200,55,"STM32G474 PCB","Homing and motion sequencing")
    arrow(c,170,298,265,298);c.setFont("Helvetica",9);c.drawString(200,306,"USB")
    arrow(c,465,298,570,298);c.drawString(493,306,"CAN FD")
    blocks=[(10,130,160,60,"Two QDD100 drives","Planar joints and feedback"),
            (205,130,175,60,"Two TMC2240 modules","NEMA 17 lift / NEMA 14 wrist"),
            (410,130,165,60,"MOSFET module","Electromagnet"),
            (605,130,165,60,"Inputs and OLEDs","Buttons, knob and displays")]
    for b in blocks:box(c,*b)
    c.setStrokeColor(INK);c.line(670,270,670,230);c.line(90,230,685,230)
    for x in [90,290,490,685]:arrow(c,x,230,x,190)
    box(c,10,10,160,55,"External 24 V rail","QDD / motor power / buck inputs")
    box(c,205,10,175,55,"External buck converters","Regulated 5 V and 3.3 V")
    box(c,410,10,165,55,"Common ground","Signal and supply references")
    box(c,605,10,165,55,"Jetson power adapter","Separate supply")
    arrow(c,90,65,90,130,True);arrow(c,170,38,205,38,True)
    c.setStrokeColor(POWER);c.line(25,90,490,90);c.line(25,65,25,90)
    for x in [230,490]:arrow(c,x,90,x,130,True)
    arrow(c,290,65,290,130,True)
    c.setStrokeColor(POWER);c.line(365,65,365,110);c.line(365,110,745,110)
    arrow(c,745,110,745,130,True);c.line(745,110,780,110);c.line(780,110,780,260);arrow(c,780,260,750,270,True)
    # Dedicated adapter supplies Jetson, separate from the motor rail and logic buck outputs.
    c.setStrokeColor(POWER);c.line(770,38,778,38);c.line(778,38,778,345);c.line(365,345,778,345);arrow(c,365,345,365,325,True)
    c.setFillColor(INK);c.setFont("Helvetica",9)
    c.drawString(265,207,"Blue lines: control and feedback. Brown lines: power routing.")
    c.save()
    c=canvas.Canvas(str(OUT/"pcb_wiring.pdf"),pagesize=(720,460))
    c.setFillColor(INK);c.setFont("Helvetica-Bold",16);c.drawString(30,430,"Final repaired custom-PCB interface wiring")
    box(c,245,180,225,150,"STM32G474RBT6 / custom PCB","Replaced MCU; 3.3 V J101 / 5 V J102")
    items=[
        (20,340,190,60,"On-board MCP2558FD","PA12 TX / PA11 RX"),
        (500,340,200,60,"Z TMC2240","PC0 STEP / PC1 DIR"),
        (20,205,190,60,"Wrist TMC2240","PA7 STEP / PB2 DIR"),
        (500,205,200,60,"MOSFET magnet module","PB12 active high"),
        (20,70,190,60,"Home switches","PC5 J0 / PC2 J1 / PC3 Z"),
        (500,70,200,60,"OLED / user controls","SPI3 / buttons / rotary input")]
    for item in items:
        box(c,*item)
        x,y,w,h,_,_=item
        c.line(x+w if x<240 else x,y+h/2,245 if x<240 else 470,255)
    c.setFont("Helvetica",8.5)
    for j,line in enumerate([
        "SPI3 shared: PC10 SCK, PC12 MOSI, PB4 MISO. Each driver/display has separate chip select.",
        "Z driver: PA6 EN, PC8 CS. Wrist driver: PB10 EN, PA15 CS.",
        "OLED selects: PC9, PA8, PA9. Shared PC11 reset and PA10 data/command.",
        "Turn button PB0. Rotary A/B PB6/PB7. Rotary pushbutton PB5.",
        "24 V remains external to the custom PCB. Motor VM and MOSFET load power use external wiring.",
        "MCP2558FD VDD=5 V, VIO=3.3 V. Grounds share a reference.",
        "MOSFET and TMC2240 modules are shown at their interface boundaries.",
    ]):c.drawString(30,58-j*8.8,line)
    c.save()
    c=canvas.Canvas(str(OUT/"interfaces.pdf"),pagesize=(780,252.5))
    box(c,15,182,190,46,"STM32G474 CAN FD","TX and RX / 3.3 V logic")
    box(c,295,182,190,46,"On-board MCP2558FD","VDD 5 V / VIO 3.3 V")
    box(c,575,182,190,46,"CANH / CANL","Jetson adapter and QDD drives")
    arrow(c,205,205,295,205);arrow(c,485,205,575,205)
    box(c,15,86,190,46,"STM32 GPIO","STEP, DIR and chip select")
    box(c,295,86,190,46,"Two TMC2240 drivers","Separate enables / shared SPI")
    box(c,575,86,190,46,"Stepper windings","Z-axis and wrist motors")
    arrow(c,205,109,295,109);arrow(c,485,109,575,109)
    c.setFillColor(INK);c.setFont("Helvetica-Bold",11)
    c.drawCentredString(390,48,"Magnet command GPIO -> MOSFET module -> electromagnet")
    c.setFont("Helvetica",10)
    c.drawCentredString(390,25,"Motor power stays external; grounds share a reference. Custom PCB used for the final demo.")
    c.save()
if __name__=="__main__":build()
