Grape Disease Identification and Early Worm Identification – Hardware-to-Cloud Grape Disease and Worm Detection
System workflow report: from sensor capture to Google Sheet results

1. Project Overview
   
GrapeGuard AI is an automated monitoring system for grape plants. A hardware unit captures two kinds of data for every sample: a photograph of the grape leaf and a vibration recording that can reveal worm activity. Both files are placed in a shared Google Drive folder. A Python watcher program picks up each new sample, runs it through two separate AI models, and writes the combined result into one Google Sheet row. No manual upload or button click is needed after the system is started.
The two models answer different questions:
•	Image model (EfficientNetV2-S): which of 7 conditions does the leaf show (diseases, healthy, or worm presence)?
•	Vibration model (1D CNN): does the vibration signal indicate that a worm is present?
Using both gives two independent pieces of evidence about worm presence, which can be compared in the sheet.


3. End-to-End Workflow at a Glance
Step	Stage	What happens	Output
1	Hardware capture	The unit takes a leaf image and records vibration for 10 seconds	image_052.jpg and image_052_vib.csv
2	Upload	Both files are saved to the same Google Drive folder	Files visible in the shared folder
3	Detection	The watcher polls the folder every 10 seconds and finds unprocessed images	List of new images
4	Image analysis	The image is sent to the Spring Boot API, which runs the EfficientNetV2-S model	Disease class and confidence
5	Vibration pairing	The watcher looks for the file named <image name>_vib.csv	Matching vibration file
6	Vibration analysis	The CSV is parsed, normalised and passed to the 1D CNN	Worm Present / No Worm and confidence
7	Logging	One row with both results is added to the Google Sheet	Final record
8	Bookkeeping	The file ID is saved so the sample is never processed twice	Processed list


4. Hardware and Data Acquisition
The hardware unit produces two files per sample, linked by a shared name:
•	Leaf image (JPG/PNG): a photograph of the grape leaf, later resized to 224 × 224 pixels for the model.
•	Vibration file (CSV): a 10-second recording sampled every 4 ms, giving 2,500 intensity readings. The file begins with summary lines computed by the sensor unit (peak_100ms, peak_4ms, avg_100ms, total_events, status, duration_ms, sample_ms), followed by a time_ms,intensity table.
The naming rule is the key to pairing: image image_052.jpg belongs with image_052_vib.csv.
Hardware details to confirm and add before submission: sensor type, camera/controller board, power supply, and how files reach Google Drive (direct upload, gateway PC, or phone).


5. Cloud Storage and the Drive Watcher

Google Drive acts as the hand-off point between hardware and software. A Python program (drive_watcher_combined.py) signs in with a Google service account that has been given access to one Drive folder and one Google Sheet. It checks the folder every 10 seconds and processes only files it has not handled before.
To avoid repeated work, each processed image's Drive file ID is remembered in two places: the sheet itself and a local file (processed_ids.json). On restart, the watcher skips every sample already recorded.


6. Image Model – Leaf Condition Classification
   
The image model is an EfficientNetV2-S network trained with transfer learning in two phases: first the head only (backbone frozen), then fine-tuning of the last 30 backbone layers at a very low learning rate. It was exported to ONNX format and is served by a Spring Boot application using ONNX Runtime.
•	Endpoint: POST /api/predict accepts a JPG or PNG; GET /api/health confirms the service is running.
•	Pre-processing: resize to 224 × 224, RGB, pixel values 0–255 (the model contains its own rescaling).
•	Output: a score for each of 7 classes; the highest becomes the prediction, returned with a confidence percentage.
The 7 classes, in the order used during training, are: Powdery Mildew, Bacterial Leaf Spot, Healthy Leaves, Downy Mildew, Black Rot, Worm Presence, Leaf Blight.
The watcher converts the image result into a TRUE/FALSE Worm Presence value (TRUE only when the predicted class is Worm Presence).


7. Vibration Model – Worm Activity Detection
   
The vibration model is a 1D Convolutional Neural Network built in PyTorch (WormCNN). It reads the raw vibration waveform and decides whether worm activity is present.
•	Input: 2,500 intensity values (padded or cut to this length), scaled with the saved scaler (scaler.pkl) used in training.
•	Architecture: three convolution blocks (16, 32 and 64 filters, each with batch normalisation, ReLU and max-pooling), a global average pool, and a small classifier ending in 2 outputs.
•	Output: a probability for No Worm and Worm Present; the larger one is reported with its confidence.
This model runs directly inside the watcher program, using worm_cnn_model.pth and scaler.pkl.


8. Result Logging in Google Sheets
   
Each processed sample becomes one row. The image result is produced first, then the vibration result is added.
Column	Content
Timestamp	Time the sample was processed
File Name	Image file name
Image Link	Link to the image in Drive
Prediction	Image model class (for example, Powdery Mildew)
Confidence	Image model confidence (%)
File ID	Drive ID used to prevent duplicates
Worm Presence	TRUE / FALSE from the image model
Vibration File	Name of the paired CSV
Vibration Result	Worm Present / No Worm
Vibration Confidence	Vibration model confidence (%)
Older rows from earlier versions of the system are kept unchanged.


9. Reliability and Error Handling

•	Late vibration file: if the image arrives before its CSV, the watcher keeps the image result and waits up to 2 minutes. If the CSV still has not arrived, the row is written with NOT FOUND in the vibration columns.
•	API offline: if the Spring Boot service is down, the watcher waits and retries without marking the image as failed.
•	Bad files: a file that fails three times is logged as an error, and the system moves on. A failed vibration file still saves the image result.
•	Format handling: images other than JPG/PNG are converted to JPEG before analysis.
•	No duplicates: processed file IDs are stored in the sheet and in a local record.


10. How to Run the System

1.	Start the Spring Boot application (image model).
2.	Make sure worm_cnn_model.pth, scaler.pkl and the Google key file are in the project folder.
3.	Start the watcher with run_watcher.bat (or python drive_watcher_combined.py).
4.	The hardware uploads new image and vibration files to the Drive folder.
5.	New rows appear in the Google Sheet within about one polling cycle.



11. Limitations and Future Work

•	Two worm indicators: the sheet shows the image result and the vibration result side by side. A single combined "final worm status" rule (for example, TRUE if either model detects a worm) could be added.
•	Consistency checks: the class order and the image pre-processing must match the training notebook exactly in every component, otherwise predictions will be mislabelled.
•	Connectivity: the system depends on internet access for Google Drive and Sheets; local buffering on the hardware would add resilience.
•	Security: the Google service-account key must be kept private and replaced if it is ever exposed.
•	Possible extensions: alerts (email or SMS) when disease or worms are detected, a live dashboard, and retraining with more field images and vibration recordings.
11. Summary
GrapeGuard AI connects a field hardware unit to two AI models through Google Drive and records everything in a Google Sheet. The image model classifies the leaf condition, the vibration model confirms worm activity from the sensor signal, and an automated watcher links the two files by name and logs a single combined record without manual steps.
