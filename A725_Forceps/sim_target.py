"""Run the supplied PhysX pick with a custom palm waypoint in world mm."""
import argparse #Read the coordinates from the command line which is from commander
import math #Check that if the coordinates are finite and valid such as nan、inf
import sys # Read or revise the commandline
import traceback #Show the error stack when exception occurs

parser = argparse.ArgumentParser(description=__doc__)#Build a command line parser with the description of this script(命令列參數解析器)
parser.add_argument("xyz", nargs="*", type=float, help="hold position X Y Z (mm)")# Set that xyz is a choosable positional argument, which can be 0 or more(that is what nargs="*" means), and the type is float. The help message is "hold position X Y Z (mm)"
xyz = parser.parse_args().xyz or [352., -380., 522.8]#If xyz is not specified, use the default value [352., -380., 522.8]
if len(xyz) != 3 or not all(map(math.isfinite, xyz)):#CHeck if the length of xyz is 3 and all the elements are finite numbers. If not, raise an error.
    parser.error("Specify three finite coordinates in mm")
x, y, z = xyz#Split the xyz into x, y, z, and x,y,z can be used in the following code. The unit is mm.
if z <= 490.8:
    parser.error("The lift target must be above the grasp height of 490.8 mm")# Hight of the grasp is 490.8 mm, so the lift target must be above this height.
sys.argv = sys.argv[:1]  # Do not pass coordinates to Kit.
import Run_Forceps as task #sys.argv includes the script name(程式名稱)and any command line arguments（使用者輸入座標）. We keep only the script name and discard the rest, so that Isaac sim (Kit) does not receive the coordinates.After doing this, we import Run_Forceps.py and called it task. This allows us to use  task.single(...) to do simulation and get the position by task.work.
try: #Start to deal with an error, if an error occurs, the code in the try block will be skipped and the code in the except block will be executed.(裡面的步驟若發生例外，會交給下方的 except 處理)
    from Forceps_Metrics import analyze #analyze is used to analyze the results of the simulation and generate metrics based on the recorded data. It is imported from Forceps_Metrics.py.analyze 計算模擬指標
    from Forceps_Replay import build #build us used to build a replay of the simulation results. It is imported from Forceps_Replay.py.build 建立檢視用的回放場景
    import json # We put the results into a json file, so we need to import json module.json 則負責把分析結果存成 JSON 檔。

    print("Hold target (world mm)", xyz, flush=True) # Print the hold target coordinates in world mm to the console and flush the output buffer to ensure that the message is displayed immediately.
    task.single(dict(tag="A725_Forceps", export=True, dx_mm=x-352.,
                     dy_mm=y+380., lift=z-490.8))# Run the simulation single. Run_Forceps.py use single() to recieve the parameters and run the simulation.
    results = [analyze(task.work, "A725_Forceps")] # After the simulation is done, we analyze the results using analyze() function from Forceps_Metrics.py and store the results in a list called results.
    (task.work/"Forceps_results.json").write_text(json.dumps(results, indent=2))#Use json.dumps() to convert the results list into a JSON-formatted string with an indentation of 2 spaces, and write it to a file named "Forceps_results.json" in the task.work directory.先用 json.dumps() 把分析結果轉成 JSON 文字，再寫到輸出目錄中的 Forceps_results.json。indent=2 會加入縮排，讓檔案比較容易閱讀。
    build(task.work)# Use build() function from Forceps_Replay.py to create a replay of the simulation results in the task.work directory. This allows for visual inspection of the simulation.回放讓人能檢視記錄下來的模擬過程；它不是重新執行 PhysX 模擬。
    print("Finished", task.work, results[0]["minimum_visual_bottom_clearance_mm"], "mm", flush=True)
except Exception:# If any exception occurs during the try block, the code in this except block will be executed. This is a catch-all for any errors that may arise during the simulation, analysis, or replay building process.
    traceback.print_exc() # Print the infomation about error.
    task.app.close(exit_code=1)# Shutdown the Isaac Sim application with an exit code of 1, indicating that an error occurred. This ensures that the application is properly closed even in the event of an error.
    raise# Reraise the exception to propagate the error up the call stack. This allows for further handling or logging of the error outside of this script.讓呼叫端也知道這次執行失敗
task.app.close()# If no exception occurs, close the Isaac Sim application gracefully after the simulation, analysis, and replay building are completed successfully. This ensures that resources are released properly and the application exits cleanly.
