import numpy
import matplotlib.pyplot as plt
import os
import sys

import evaluate_rpe #TUM evaluation suite

###########################################
#          CONFIGURATION
###########################################
dvo_id = True          #intensity-depth
dvo_d  = True          #depth
pdp_idn= True          #intensity-depth-normals
pdp_id = True          #intensity-depth
pdp_dn = True          #depth-normals
pdp_d  = True          #depth
###########################################

dvo_precomputed = False

###########################################
#              LABELS
###########################################
label_dvo = 'DVO'
label_dvo_depth_only = 'DVO d'
label_pdp = 'PDP'
label_pdp_depth_normals = 'PDP dn'
label_pdp_depth_intensity = 'PDP id'
label_pdp_depth_only = 'PDP d'
###########################################


cd_back = 'cd ..'
datasets = []
groundtruth_filename = "groundtruth.txt"
dvo_evaluation_file = "dvo_output_eval.txt"
dvo_evaluation_file_d = "dvo_output_eval_d.txt"
pdp_evaluation_file = "pdp_output_eval.txt"
pdp_evaluation_file_dn = "pdp_output_eval_dn.txt"
pdp_evaluation_file_di = "pdp_output_eval_di.txt"
pdp_evaluation_file_d = "pdp_output_eval_d.txt"

depth_topic = "/camera/depth/image"
rgb_topic = "/camera/rgb/image_color"

output_result_filename = "evaluation_results.txt"

# tum evaluation params
max_pairs = '10000'
fixed_delta = True
delta = '1'
delta_unit = 's'
offset = '0'
scale = '1'

cumulative_results = []


class bcolors:
    VIOLET = '\033[95m'
    BLUE = '\033[94m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    RED = '\033[91m'
    ENDC = '\033[0m'
    UNDERLINE = '\033[4m'

class Stats:
    def __init__(self, name, result):
        self.name = name
        self.trans_error = numpy.array(result)[:,4]
        self.rot_error = numpy.array(result)[:,5]
        self.pose_pairs = len(self.trans_error)
        self.trans_rmse = numpy.sqrt(numpy.dot(self.trans_error,self.trans_error) / len(self.trans_error))
        self.trans_mean = numpy.mean(self.trans_error)
        self.trans_median = numpy.median(self.trans_error)
        self.trans_std = numpy.std(self.trans_error)   
        self.trans_min = numpy.min(self.trans_error)   
        self.trans_max = numpy.max(self.trans_error)   
        self.rot_rmse = (numpy.sqrt(numpy.dot(self.rot_error,self.rot_error) / len(self.rot_error)) * 180.0 / numpy.pi)
        self.rot_mean = (numpy.mean(self.rot_error) * 180.0 / numpy.pi)
        self.rot_median = (numpy.median(self.rot_error) * 180.0 / numpy.pi)
        self.rot_std = (numpy.std(self.rot_error) * 180.0 / numpy.pi)
        self.rot_min = (numpy.min(self.rot_error) * 180.0 / numpy.pi)
        self.rot_max = (numpy.max(self.rot_error) * 180.0 / numpy.pi)


def getPlotColor(mode):
    if(mode == label_dvo):
        return '#00cc00'
    if(mode == label_dvo_depth_only):
        return '#009900'
    if(mode == label_pdp):
        return '#3399ff'
    if(mode == label_pdp_depth_normals):
        return '#6666ff'
    if(mode == label_pdp_depth_intensity):
        return '#ff6666'
    if(mode == label_pdp_depth_only):
        return '#ff6600'
    return '#ffffff'
        
def dvo_command(dirpath):
    filepath = dirpath + '.txt'
    command = 'rosrun srrg_dvo_wrapper srrg_dvo_app -t '+depth_topic+' -rgbt '+rgb_topic+' -eval ' + dvo_evaluation_file + ' -o dvo_output.txt ' + filepath
    return command

def dvo_command_no_intensity(dirpath):
    filepath = dirpath + '.txt'
    command = 'rosrun srrg_dvo_wrapper srrg_dvo_app -omega-intensity 0 -t '+depth_topic+' -rgbt '+rgb_topic+' -eval ' + dvo_evaluation_file_d + ' -o dvo_output.txt ' + filepath
    return command

def pdp_command(dirpath):
    filepath = dirpath + '.txt'
    command = 'rosrun srrg_projective_icp pdp_tracker_test -t '+depth_topic+' -rgbt '+rgb_topic+' -eval ' + pdp_evaluation_file + ' -o pdp_output.txt ' + filepath
    return command

def pdp_command_no_intensity(dirpath):
    filepath = dirpath + '.txt'
    command = 'rosrun srrg_projective_icp pdp_tracker_test -omega-intensity 0 -t '+depth_topic+' -rgbt '+rgb_topic+' -eval ' + pdp_evaluation_file_dn + ' -o pdp_output.txt ' + filepath
    return command

def pdp_command_no_normal(dirpath):
    filepath = dirpath + '.txt'
    command = 'rosrun srrg_projective_icp pdp_tracker_test -omega-normals 0 -t '+depth_topic+' -rgbt '+rgb_topic+' -eval ' + pdp_evaluation_file_di + ' -o pdp_output.txt ' + filepath
    return command

def pdp_command_depth_only(dirpath):
    filepath = dirpath + '.txt'
    command = 'rosrun srrg_projective_icp pdp_tracker_test -omega-normals 0 -omega-intensity 0 -t '+depth_topic+' -rgbt '+rgb_topic+' -eval ' + pdp_evaluation_file_d + ' -o pdp_output.txt ' + filepath
    return command


def benchmark(estimated_file, groundtruth_file):
    traj_gt = evaluate_rpe.read_trajectory(groundtruth_file)
    traj_est = evaluate_rpe.read_trajectory(estimated_file)
    result = evaluate_rpe.evaluate_trajectory(traj_gt,
                                              traj_est,
                                              int(max_pairs),
                                              fixed_delta,
                                              float(delta),
                                              delta_unit,
                                              float(offset),
                                              float(scale))
    return result

def getColoredString(dvo, pdp):
    dvo_str=''
    pdp_str=''
    if(dvo < pdp):
        dvo_str = bcolors.GREEN + str(dvo) + bcolors.ENDC
        pdp_str = bcolors.RED + str(pdp) + bcolors.ENDC
    else:
        dvo_str = bcolors.RED + str(dvo) + bcolors.ENDC
        pdp_str = bcolors.GREEN + str(pdp) + bcolors.ENDC
    return dvo_str, pdp_str


def printSingleStat(stat):
    print stat.name + "\t\t"+ str(stat.pose_pairs) + "\t\t"+ "%.4f\t\t"%stat.trans_rmse+ "%.4f\t\t"%stat.trans_mean + "%.4f\t\t"%stat.trans_median+ "%.4f\t\t"%stat.trans_std+ "%.4f\t\t"%stat.trans_min +"%.4f\t\t"%stat.trans_max+ "%.4f\t\t"%stat.rot_rmse+ "%.4f\t\t"%stat.rot_mean+ "%.4f\t\t"%stat.rot_median+ "%.4f\t\t"%stat.rot_std+ "%.4f\t\t"%stat.rot_min + "%.4f\t\t"%stat.rot_max
    
def printResults(dataset, dvo_stats, pdp_stats):
    #print dataset name
    print bcolors.RED + "\nDataset: " + dataset + bcolors.ENDC
    print bcolors.GREEN+ "approach" + "\t"+ "pose_pairs" + "\t"+ "trans_rmse[m]  " + "\t"+ "trans_mean[m]  " + "\t"+ "trans_median[m]" + "\t"+ "trans_std[m]   " + "\t"+ "trans_min[m]   " + "\t"+ "trans_max[m]   " + "\t"+ bcolors.BLUE+ "rot_rmse[deg]  " + "\t"+ "rot_mean[deg]  " + "\t"+ "rot_median[deg]" + "\t"+ "rot_std[deg]   " + "\t"+ "rot_min[deg]   " + "\t"+"rot_max[deg]   " + "\t"+ bcolors.ENDC
    for stat in dvo_stats:
        printSingleStat(stat)
    for stat in pdp_stats:
        printSingleStat(stat)
    
    

# def printResults(dataset, dvo_stats, pdp_stats):
#     dvo_pose_pairs = dvo_stats.pose_pairs
#     pdp_pose_pairs = pdp_stats.pose_pairs
#     # TRANSLATIONAL STATS
#     dvo_trans_rmse_str, pdp_trans_rmse_str = getColoredString(dvo_stats.trans_rmse, pdp_stats.trans_rmse)
#     dvo_trans_mean_str, pdp_trans_mean_str = getColoredString(dvo_stats.trans_mean, pdp_stats.trans_mean)
#     dvo_trans_median_str, pdp_trans_median_str = getColoredString(dvo_stats.trans_median, pdp_stats.trans_median)
#     dvo_trans_std_str, pdp_trans_std_str = getColoredString(dvo_stats.trans_std, pdp_stats.trans_std)
#     dvo_trans_min_str, pdp_trans_min_str = getColoredString(dvo_stats.trans_min, pdp_stats.trans_min)
#     dvo_trans_max_str, pdp_trans_max_str = getColoredString(dvo_stats.trans_max, pdp_stats.trans_max)
#     dvo_rot_rmse_str, pdp_rot_rmse_str = getColoredString(dvo_stats.rot_rmse, pdp_stats.rot_rmse)
#     dvo_rot_mean_str, pdp_rot_mean_str = getColoredString(dvo_stats.rot_mean, pdp_stats.rot_mean)
#     dvo_rot_median_str, pdp_rot_median_str = getColoredString(dvo_stats.rot_median, pdp_stats.rot_median)
#     dvo_rot_std_str, pdp_rot_std_str = getColoredString(dvo_stats.rot_std, pdp_stats.rot_std)
#     dvo_rot_min_str, pdp_rot_min_str = getColoredString(dvo_stats.rot_min, pdp_stats.rot_min)
#     dvo_rot_max_str, pdp_rot_max_str = getColoredString(dvo_stats.rot_max, pdp_stats.rot_max)
    
#     print bcolors.YELLOW + "\nDataset: " + dataset + bcolors.ENDC
        
#     print "comparison                       DVO result\t\tPDP result"
#     print "compared_pose_pairs              " + str(dvo_pose_pairs) + "\t\t" + str(pdp_pose_pairs)
#     print "translational_error.rmse[m]      " + dvo_trans_rmse_str + "\t\t" + pdp_trans_rmse_str
#     print "translational_error.mean[m]      " + dvo_trans_mean_str + "\t\t" + pdp_trans_mean_str
#     print "translational_error.median[m]    " + dvo_trans_median_str + "\t\t" + pdp_trans_median_str
#     print "translational_error.std[m]       " + dvo_trans_std_str + "\t\t" + pdp_trans_std_str
#     print "translational_error.min[m]       " + dvo_trans_min_str + "\t\t" + pdp_trans_min_str
#     print "translational_error.max[m]       " + dvo_trans_max_str + "\t\t" + pdp_trans_max_str

#     print "rotational_error.rmse[deg]       " + dvo_rot_rmse_str + "\t\t" + pdp_rot_rmse_str
#     print "rotational_error.mean[deg]       " + dvo_rot_mean_str + "\t\t" + pdp_rot_mean_str
#     print "rotational_error.median[deg]     " + dvo_rot_median_str + "\t\t" + pdp_rot_median_str
#     print "rotational_error.std[deg]        " + dvo_rot_std_str + "\t\t" + pdp_rot_std_str
#     print "rotational_error.min[deg]        " + dvo_rot_min_str + "\t\t" + pdp_rot_min_str
#     print "rotational_error.max[deg]        " + dvo_rot_max_str + "\t\t" + pdp_rot_max_str


def writeResult(dataset, dvo_stats, pdp_stats, output_result_filename):
    out_file = open(output_result_filename, "a")
    out_file.write("********************************************************************\n")
    out_file.write("Dataset:\t"+dataset+"\n")
    out_file.write("\t DVO \t PDP\n")
    out_file.write("pose pairs:     \t"+str(dvo_stats.pose_pairs)+"\t"+str(pdp_stats.pose_pairs)+"\n")
    out_file.write("trans.rmse[m]:  \t"+str(dvo_stats.trans_rmse)+"\t"+str(pdp_stats.trans_rmse)+"\n")
    out_file.write("trans.mean[m]:  \t"+str(dvo_stats.trans_mean)+"\t"+str(pdp_stats.trans_mean)+"\n")    
    out_file.write("trans.median[m]:\t"+str(dvo_stats.trans_median)+"\t"+str(pdp_stats.trans_median)+"\n")
    out_file.write("trans.std[m]:   \t"+str(dvo_stats.trans_std)+"\t"+str(pdp_stats.trans_std)+"\n")        
    out_file.write("trans.min[m]:   \t"+str(dvo_stats.trans_min)+"\t"+str(pdp_stats.trans_min)+"\n")        
    out_file.write("trans.max[m]:   \t"+str(dvo_stats.trans_max)+"\t"+str(pdp_stats.trans_max)+"\n")        
    out_file.write("rot.rmse[m]:    \t"+str(dvo_stats.rot_rmse)+"\t"+str(pdp_stats.rot_rmse)+"\n")
    out_file.write("rot.mean[m]:    \t"+str(dvo_stats.rot_mean)+"\t"+str(pdp_stats.rot_mean)+"\n")    
    out_file.write("rot.median[m]:  \t"+str(dvo_stats.rot_median)+"\t"+str(pdp_stats.rot_median)+"\n")
    out_file.write("rot.std[m]:     \t"+str(dvo_stats.rot_std)+"\t"+str(pdp_stats.rot_std)+"\n")        
    out_file.write("rot.min[m]:     \t"+str(dvo_stats.rot_min)+"\t"+str(pdp_stats.rot_min)+"\n")        
    out_file.write("rot.max[m]:     \t"+str(dvo_stats.rot_max)+"\t"+str(pdp_stats.rot_max)+"\n")
    out_file.write("********************************************************************\n")
    out_file.close()

def plotResult(cumulative_results):
    dataset_number = len(cumulative_results)
    
    datasets = []
    dvo_stats = []
    pdp_stats = []
    
    for result in cumulative_results:
        datasets.append(result[0])
        dvo_stats.append(result[1])
        pdp_stats.append(result[2])

    dvo_approaches_number = len(dvo_stats[0])
    pdp_approaches_number = len(pdp_stats[0])

    fig, ax = plt.subplots(2,1)
    index = numpy.arange(dataset_number)    
    bar_width = 0.1
    opacity = 0.8
    error_config = {'ecolor': '0.3'}
    
    for approach in range(dvo_approaches_number):
        trans_rmse = []
        trans_std = []
        rot_rmse = []
        rot_std = []
        for result in cumulative_results:
            trans_rmse.append(result[1][approach].trans_rmse)
            trans_std.append(result[1][approach].trans_std)
            rot_rmse.append(result[1][approach].rot_rmse)
            rot_std.append(result[1][approach].rot_std)
                        
        ax[0].bar(index + approach*bar_width, trans_rmse, bar_width,
                alpha=opacity,
                color=getPlotColor(cumulative_results[0][1][approach].name),
                yerr=trans_std,
                error_kw=error_config,
                label=cumulative_results[0][1][approach].name)

        ax[1].bar(index + approach*bar_width, rot_rmse, bar_width,
                alpha=opacity,
                color=getPlotColor(cumulative_results[0][1][approach].name),
                yerr=rot_std,
                error_kw=error_config,
                label=cumulative_results[0][1][approach].name)

        
    for approach in range(pdp_approaches_number):
        trans_rmse = []
        trans_std = []
        rot_rmse = []
        rot_std = []
        for result in cumulative_results:
            trans_rmse.append(result[2][approach].trans_rmse)
            trans_std.append(result[2][approach].trans_std)
            rot_rmse.append(result[2][approach].rot_rmse)
            rot_std.append(result[2][approach].rot_std)
                        
        ax[0].bar(index + dvo_approaches_number*bar_width + approach*bar_width, trans_rmse, bar_width,
                  alpha=opacity,
                  color=getPlotColor(cumulative_results[0][2][approach].name),
                  yerr=trans_std,
                  error_kw=error_config,
                  label=cumulative_results[0][2][approach].name)

        ax[1].bar(index + dvo_approaches_number*bar_width + approach*bar_width, rot_rmse, bar_width,
                  alpha=opacity,
                  color=getPlotColor(cumulative_results[0][2][approach].name),
                  yerr=rot_std,
                  error_kw=error_config,
                  label=cumulative_results[0][2][approach].name)


    plt.xlabel('Dataset')
    ax[0].set_ylabel('RMSE +- std [m]')
    ax[1].set_ylabel('RMSE +- std [deg]')
    ax[0].set_title('Translational Error')
    ax[1].set_title('Rotational Error')
    plt.xticks(index + bar_width / (dvo_approaches_number+pdp_approaches_number), datasets, rotation=10)
    plt.legend()

    plt.tight_layout()
    plt.show()
    
    
    
if __name__ == '__main__':

    #store current path
    current_dir = os.getcwd()
    
    ## Step 1: scanning filesystem and recovering dataset name (folder name)
    directories = os.listdir('.')
    for dir in directories:
        #print 'tring to access:\t' + dir        
        if(os.path.isdir(dir)):
            print bcolors.BLUE +  'Dataset detected:\t' + dir + bcolors.ENDC
            datasets.append(dir)

    ## Step 2: 
    for dataset in datasets:
        dvo_tests = []
        pdp_tests = []
        dvo_evaluation_files = []
        pdp_evaluation_files = []
        # get commands
        if(dvo_id):
            mode = label_dvo
            dvo_tests.append([mode,dvo_command(dataset)])
            dvo_evaluation_files.append([mode,dvo_evaluation_file])
        if(dvo_d):
            mode = label_dvo_depth_only
            dvo_tests.append([mode,dvo_command_no_intensity(dataset)])
            dvo_evaluation_files.append([mode,dvo_evaluation_file_d])
        if(pdp_idn):
            mode = label_pdp
            pdp_tests.append([mode,pdp_command(dataset)])
            pdp_evaluation_files.append([mode,pdp_evaluation_file])
        if(pdp_dn):
            mode = label_pdp_depth_normals
            pdp_tests.append([mode,pdp_command_no_intensity(dataset)])
            pdp_evaluation_files.append([mode,pdp_evaluation_file_dn])
        if(pdp_id):
            mode = label_pdp_depth_intensity
            pdp_tests.append([mode,pdp_command_no_normal(dataset)])
            pdp_evaluation_files.append([mode,pdp_evaluation_file_di])
        if(pdp_d):
            mode = label_pdp_depth_only
            pdp_tests.append([mode,pdp_command_depth_only(dataset)])
            pdp_evaluation_files.append([mode,pdp_evaluation_file_d])
                        

        # enter the dataset
        os.chdir(current_dir)
        os.chdir(dataset)
        # run dvo and pdp
        print bcolors.YELLOW + "working in:\t" + os.getcwd() + bcolors.ENDC
        for dvo_test in dvo_tests:
            print bcolors.BLUE + "running DVO:\t" + dvo_test[1] + bcolors.ENDC
            print bcolors.RED + "modality:\t" + dvo_test[0] + bcolors.ENDC
            if(dvo_precomputed == False):
                os.system(dvo_test[1])
        for pdp_test in pdp_tests:
            print bcolors.BLUE + "running PDP:\t" + pdp_test[1] + bcolors.ENDC
            print bcolors.RED + "modality:\t" + pdp_test[0] + bcolors.ENDC
            os.system(pdp_test[1])

        # leave the dataset
        os.chdir("..")
        
        # perform evaluation
        dvo_stats = []
        pdp_stats = []
        
        groundtruth_path = dataset + '/' + groundtruth_filename
        for dvo_eval_file in dvo_evaluation_files:
            filepath = dataset + '/' + dvo_eval_file[1]
            dvo_result = benchmark(filepath, groundtruth_path)
            dvo_stats.append(Stats(dvo_eval_file[0],dvo_result))
        for pdp_eval_file in pdp_evaluation_files:
            filepath = dataset + '/' + pdp_eval_file[1]
            pdp_result = benchmark(filepath, groundtruth_path)
            pdp_stats.append(Stats(pdp_eval_file[0],pdp_result))
            
       
        # print on terminal
        print "*************EVALUATION RESULTS*****************\n"
        printResults(dataset, dvo_stats, pdp_stats)
        print "************************************************\n"
        #store
        cumulative_results.append([dataset, dvo_stats, pdp_stats])
            
    ## STEP 2.5: visualize all
    for result in cumulative_results:
        dataset = result[0]
        dvo_stats = result[1]
        pdp_stats = result[2]
        print "*************EVALUATION RESULTS*****************\n"
        printResults(dataset, dvo_stats, pdp_stats)
        print "************************************************\n"
        ## Step 3: write on file
        #writeResult(dataset, dvo_stats, pdp_stats, output_result_filename)

    ## STEP 4: plot
    plotResult(cumulative_results)
        
