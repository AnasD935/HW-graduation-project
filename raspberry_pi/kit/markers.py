"""Produce A4 vector artwork. Each black code measures 50 mm at 100% scale."""
from pathlib import Path
import cv2
ar=cv2.aruco
dictionary=ar.getPredefinedDictionary(ar.DICT_4X4_50)
draw=ar.generateImageMarker if hasattr(ar,'generateImageMarker') else ar.drawMarker
commands=['2.834645669 0 0 2.834645669 0 0 cm']
def label(x,y,size,value,color='0.07 0.25 0.21'):
    commands.append(f'{color} rg BT /F {size} Tf {x} {y} Td ({value}) Tj ET')
label(17,277,7,'ViraBot   /   Field markers')
label(17,266,3.6,'ArUco    DICT_4X4_50     /     A4     /     Print at 100% actual size. Disable fit to page.')
label(17,258,3.3,'Cut along the guides. Keep the full white margin. Mount flat with the label above the code.')
for tag,title in enumerate(['LEFT','FRONT','RIGHT','HOME'],1):
    x=17+((tag-1)%2)*92
    y=157-((tag-1)//2)*100
    commands.append(f'0.65 0.74 0.7 RG .18 w [2 1] 0 d {x} {y} 84 90 re S')
    label(x+6,y+81,4.2,f'0{tag}    /    {title}')
    bits=draw(dictionary,tag,60)
    commands.append('0 g')
    for i in range(6):
        for j in range(6):
            if bits[10*i+5,10*j+5]==0:
                commands.append(f'{x+17+j*50/6:.5f} {y+13+(5-i)*50/6:.5f} 8.33334 8.33334 re f')
label(17,42,3.7,'Check before mounting')
label(17,34,3.2,'Measure the black square, excluding white space. Set tagSize to the measured width in mm.')
label(17,27,3.2,'Use one visible marker at a time. Reserve ID 4 for the return point.')
commands.append('[] 0 d 0 G .25 w 17 14 m 67 14 l 17 12 m 17 16 l 67 12 m 67 16 l S')
label(72,13,3.4,'50 mm reference')
stream='\n'.join(commands)+'\n'
objs=['<< /Type /Catalog /Pages 2 0 R >>','<< /Type /Pages /Kids [3 0 R] /Count 1 >>','<< /Type /Page /Parent 2 0 R /MediaBox [0 0 595.2756 841.8898] /Resources << /Font << /F 4 0 R >> >> /Contents 5 0 R >>','<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>',f'<< /Length {len(stream)} >>\nstream\n{stream}endstream']
pdf='%PDF-1.4\n'
xref='xref\n0 6\n0000000000 65535 f \n'
for n,obj in enumerate(objs,1):
    xref+=f'{len(pdf):010} 00000 n \n'
    pdf+=f'{n} 0 obj\n{obj}\nendobj\n'
pdf+=xref+f'trailer\n<< /Size 6 /Root 1 0 R >>\nstartxref\n{len(pdf)}\n%%EOF\n'
Path(__file__).with_name('ViraBot-ArUco.pdf').write_bytes(pdf.encode('ascii'))
