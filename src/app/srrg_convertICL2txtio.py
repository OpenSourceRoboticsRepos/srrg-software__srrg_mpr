#!/ usr / bin / python

from PIL import Image
import sys
import os

#This method convert the PNG ICL (in TUM format) - like depth images
#in PGM GiorgioTXTIO - like depth images
def convertToPGM(filename, new_filename):
        im = Image.open(filename)
        pixelMap = im.load()
        
        img = Image.new( im.mode, im.size)
        pixelsNew = img.load()
        for i in range(img.size[0]):
                for j in range(img.size[1]):
                        pixelsNew[i,j] = pixelMap[i,j]/5
        im.close()
        img.save(new_filename) 
        img.close()



association_file=sys.argv[1]
output_file=sys.argv[2]

print '\nAssociation File: ', str(association_file)

#TUM camera intrinsics
fx = 525.0  # focal length x
fy = 525.0  # focal length y
cx = 319.5  # optical center x
cy = 239.5  # optical center y

rgb_topic = '/camera/rgb/image_color '
camera_frame_rgb = '/openni_rgb_optical_frame '
depth_topic = '/camera/depth/image '

depth_dir_converted = 'depth_converted/'
os.makedirs(depth_dir_converted)

#txtio strings
PINHOLE_IMAGE_MESSAGE = 'PINHOLE_IMAGE_MESSAGE '
SEQ = 1
ODOMETRY = '0 0 0 0 0 0 0 0  0.001 '
CAMERA_MATRIX = str(fx) + ' 0 ' + str(cx) + ' 0 ' + str(fy) + ' ' + str(cy) + ' '

f=open(str(output_file),'w')

for line in open(str(association_file)):
	content = line.split()
	depth_time = content[0] + ' '
	depth_img = content[1]
	rgb_time = content[2] + ' '
	rgb_img = content[3] + ' '
        
        #parse depth_img, obtain a new image name
        depth_img_split = depth_img.split('/')
        depth_img_converted = depth_img_split[len(depth_img_split)-1]
        depth_img_converted = depth_img_converted.split('png')[0]
        depth_img_converted = depth_dir_converted + depth_img_converted + 'pgm'

        #convert depth image to PGM and put them in the new directory
        convertToPGM(depth_img, depth_img_converted)
        
        #write the txtio message
	txtio_rgb_string = PINHOLE_IMAGE_MESSAGE + rgb_topic + camera_frame_rgb + str(SEQ) + ' ' + rgb_time + ODOMETRY + rgb_img + CAMERA_MATRIX
	txtio_depth_string = PINHOLE_IMAGE_MESSAGE + depth_topic + camera_frame_rgb + str(SEQ) + ' ' + depth_time + ODOMETRY + depth_img_converted + ' ' + CAMERA_MATRIX
	f.write(txtio_rgb_string + "\n")
	f.write(txtio_depth_string + "\n")
	SEQ=SEQ+1
	
f.close()
print 'TxtIO file written'
print 'Output File:      ', str(output_file) + "\n"
