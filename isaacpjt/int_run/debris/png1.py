from common import *
o=occ_with(set()); im=np.zeros((880,1540,3),np.uint8)+255; im[unk]=(200,200,200); im[occ0]=(0,0,0); im[base_occ&~occ0]=(150,80,200); dd=o&~base_occ; im[dd]=(220,60,40)
Image.fromarray(im[::-1]).resize((3080,1760),0).save("/tmp/claude-1000/s/399875223235/scratchpad/ov.png")
