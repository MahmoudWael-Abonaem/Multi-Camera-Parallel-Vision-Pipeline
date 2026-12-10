#include <QImage>
#include <QThread>
#include <opencv2/core/utility.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

const int      Slot_Count       = 8;
const double   Ball_Chance      = 0.70;
const double   Defect_Chance    = 0.40;
const double   Roll_Step_Deg    = 40.0;
const double   Diameter_Min_Mm  = 28.0;
const double   Diameter_Max_Mm  = 32.0;
const unsigned Random_Seed      = 42;

const double   Station_Rate[3]  = {8.0, 10.0, 12.0};
const double   Jitter_Share     = 0.10;
const int      Run_Seconds      = 30;
const size_t   Queue_Limit      = 50;

const int      Slot_Px          = 120;
const double   Px_Per_Mm        = 3.0;
const double   Quarter_Span_Deg = 90.0;
const double   Half_Span_Deg    = 180.0;

const int      Min_Ball_Px      = 5000;
const int      Dark_Max_V       = 25;
const int      Color_Min_S      = 100;
const int      Color_Min_V      = 50;
const double   Black_Min_Share  = 0.04;
const double   Color_Min_Share  = 0.05;
const int      Defect_Min_Votes = 2;

const double   Palette[4][3]    = {{200, 30, 30}, {240, 120, 20}, {240, 200, 20}, {50, 170, 40}};

enum Color  { Red, Orange, Yellow, Green, Unknown_Color };
enum Defect { No_Defect, Quarter, Half };

struct Ball {
                int    Id;
                Color  Base_Color;
                Defect Defect_Size;
                double Diameter_Mm;
                double Roll_Deg;
            };

using Slots = std::array<std::optional<Ball>, Slot_Count>;

// Return a random floating-point number in the range [Low, High)
double Random_Between(std::mt19937& Rng, double Low, double High) {return std::uniform_real_distribution<double>(Low, High)(Rng);}

// Return true with the specified probability between 0.0 and 1.0
bool Chance(std::mt19937& Rng, double Probability) {return Random_Between(Rng, 0.0, 1.0) < Probability;}

// Spawn a new ball with random properties or return an empty slot
std::optional<Ball> Make_New_Item(std::mt19937& Rng, int& Next_Id) {
                if (!Chance(Rng, Ball_Chance)) return std::nullopt;
                Ball New_Ball;
                New_Ball.Id          = Next_Id++;
                New_Ball.Base_Color  = static_cast<Color>(std::uniform_int_distribution<int>(0, 3)(Rng));
                New_Ball.Defect_Size = Chance(Rng, Defect_Chance) ? (Chance(Rng, 0.5) ? Quarter : Half) : No_Defect;
                New_Ball.Diameter_Mm = Random_Between(Rng, Diameter_Min_Mm, Diameter_Max_Mm);
                New_Ball.Roll_Deg    = Random_Between(Rng, 0.0, 360.0);
                return New_Ball;
            }

// Advance the roll angle of every ball currently on the conveyor belt
void Roll_All(Slots& Belt) {for (auto& Item : Belt) if (Item) Item->Roll_Deg = std::fmod(Item->Roll_Deg + Roll_Step_Deg, 360.0);}

// Shift all buckets one slot right, insert a new item at slot 1, and return the exited item
std::optional<Ball> Shift_Slots(Slots& Belt, std::optional<Ball> New_Item) {
                std::optional<Ball> Exited = Belt[Slot_Count - 1];
                for (int Slot_Idx = Slot_Count - 1; Slot_Idx > 0; Slot_Idx--) Belt[Slot_Idx] = Belt[Slot_Idx - 1];
                Belt[0] = New_Item;
                return Exited;
            }

// Execute one conveyor trigger step: roll existing balls, shift slots, and inject a new item
std::optional<Ball> Trigger(Slots& Belt, std::mt19937& Rng, int& Next_Id) {Roll_All(Belt); return Shift_Slots(Belt, Make_New_Item(Rng, Next_Id));}

// Return the angular span in degrees for a given defect type
double Defect_Span_Deg(Defect Defect_Type) {return Defect_Type == Quarter ? Quarter_Span_Deg : (Defect_Type == Half ? Half_Span_Deg : 0.0);}

// Render a 3D shaded ball and its rotating black defect patch onto the frame
void Draw_Ball(QImage& Img, int Center_X, int Center_Y, const Ball& Ball_Item) {
                const double Pi        = 3.14159265358979;
                const double Radius    = Ball_Item.Diameter_Mm * Px_Per_Mm / 2.0;
                const double Theta     = Ball_Item.Roll_Deg * Pi / 180.0;
                const double Sin_Theta = std::sin(Theta), Cos_Theta = std::cos(Theta);
                const double Cos_Alpha = std::cos(Defect_Span_Deg(Ball_Item.Defect_Size) / 2.0 * Pi / 180.0);
                const bool   Has_Patch = (Ball_Item.Defect_Size != No_Defect);
                const double Light[3]  = {-0.40, -0.50, 0.77};

                int Reach = static_cast<int>(Radius) + 1;
                for (int py = Center_Y - Reach; py <= Center_Y + Reach; py++) {
                    QRgb* Row = reinterpret_cast<QRgb*>(Img.scanLine(py));
                    for (int px = Center_X - Reach; px <= Center_X + Reach; px++) {
                        // Compute the 3D sphere surface normal at this pixel
                        double nx      = (px + 0.5 - Center_X) / Radius;
                        double ny      = (py + 0.5 - Center_Y) / Radius;
                        double Dist_Sq = nx * nx + ny * ny;
                        if (Dist_Sq > 1.0) continue;
                        double nz = std::sqrt(1.0 - Dist_Sq);

                        // Check if this surface point falls inside the rotated spherical defect cap
                        bool Black = Has_Patch && (nx * Sin_Theta + nz * Cos_Theta >= Cos_Alpha);

                        // Apply diffuse lighting and specular highlight
                        double Diffuse = std::max(0.0, nx * Light[0] + ny * Light[1] + nz * Light[2]);
                        double Shade   = 0.35 + 0.65 * Diffuse;
                        double Diff_2  = Diffuse * Diffuse, Diff_4 = Diff_2 * Diff_2, Diff_8 = Diff_4 * Diff_4;
                        double Shine   = Black ? 0.0 : (Diff_8 * Diff_8 * Diff_8) * 90.0;
                        int Rgb[3];
                        for (int Channel = 0; Channel < 3; Channel++) {
                            double Base  = Black ? 15.0 : Palette[Ball_Item.Base_Color][Channel];
                            Rgb[Channel] = static_cast<int>(std::min(255.0, Base * Shade + Shine));
                        }
                        Row[px] = qRgb(Rgb[0], Rgb[1], Rgb[2]);
                    }
                }
            }

// Render a full 8-bucket conveyor snapshot for a single camera trigger
QImage Draw_Frame(const Slots& Belt) {
                QImage Img(Slot_Count * Slot_Px, Slot_Px, QImage::Format_RGB32);
                Img.fill(qRgb(35, 35, 35));
                for (int Slot_Idx = 0; Slot_Idx < Slot_Count; Slot_Idx++) {
                    for (int Row_Y = 0; Row_Y < Slot_Px; Row_Y++) Img.setPixel(Slot_Idx * Slot_Px, Row_Y, qRgb(90, 90, 90));
                    if (Belt[Slot_Idx]) Draw_Ball(Img, Slot_Idx * Slot_Px + Slot_Px / 2, Slot_Px / 2, *Belt[Slot_Idx]);
                }
                return Img;
            }

struct Reading {
                int    Station, Trigger, Slot;
                Color  Seen_Color;
                double Color_Conf;
                double Diameter_Mm;
                double Black_Share;
                bool   Defect_Seen;
            };

// Convert a Qt RGB32 image into an OpenCV 3-channel BGR matrix
cv::Mat To_Bgr(const QImage& Img) {
                cv::Mat Bgra(Img.height(), Img.width(), CV_8UC4, const_cast<uchar*>(Img.constBits()), Img.bytesPerLine());
                cv::Mat Bgr;
                cv::cvtColor(Bgra, Bgr, cv::COLOR_BGRA2BGR);
                return Bgr;
            }

// Map an OpenCV HSV hue value (0-179) to one of the four ball palette colors
Color Color_From_Hue(int Hue) {
                if (Hue < 7 || Hue >= 170) return Red;
                if (Hue < 19)              return Orange;
                if (Hue < 40)              return Yellow;
                return Green;
            }

// Inspect a single bucket region using OpenCV to extract ball color, diameter, and defect presence
std::optional<Reading> Analyze_Slot(const cv::Mat& Bgr, int Slot, int Station, int Trigger) {
                cv::Mat Hsv;
                cv::cvtColor(Bgr(cv::Rect(Slot * Slot_Px, 0, Slot_Px, Slot_Px)), Hsv, cv::COLOR_BGR2HSV);

                // Segment painted and dark defect pixels into a combined ball mask
                cv::Mat Painted, Dark, Mask;
                cv::inRange(Hsv, cv::Scalar(0, Color_Min_S, Color_Min_V), cv::Scalar(179, 255, 255), Painted);
                cv::inRange(Hsv, cv::Scalar(0, 0, 0), cv::Scalar(179, 255, Dark_Max_V), Dark);
                cv::bitwise_or(Painted, Dark, Mask);
                cv::morphologyEx(Mask, Mask, cv::MORPH_CLOSE, cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5)));

                // Find the largest contour and fill it solid to form the ball disc
                std::vector<std::vector<cv::Point>> Contours;
                cv::findContours(Mask, Contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
                if (Contours.empty()) return std::nullopt;
                auto Best = std::max_element(Contours.begin(), Contours.end(),
                                             [](const auto& Left, const auto& Right) {return cv::contourArea(Left) < cv::contourArea(Right);});
                cv::Mat Disc = cv::Mat::zeros(Mask.size(), CV_8UC1);
                cv::drawContours(Disc, Contours, static_cast<int>(Best - Contours.begin()), 255, cv::FILLED);
                int Disc_Px = cv::countNonZero(Disc);
                if (Disc_Px < Min_Ball_Px) return std::nullopt;

                // Classify ball color from the median hue of painted pixels inside the disc
                cv::bitwise_and(Painted, Disc, Painted);
                int Painted_Px = cv::countNonZero(Painted);
                Color Seen     = Unknown_Color;
                if (Painted_Px >= Color_Min_Share * Disc_Px) {
                    std::vector<int> Hues;
                    for (int Row_Y = 0; Row_Y < Hsv.rows; Row_Y++)
                        for (int Col_X = 0; Col_X < Hsv.cols; Col_X++)
                            if (Painted.at<uchar>(Row_Y, Col_X)) Hues.push_back(Hsv.at<cv::Vec3b>(Row_Y, Col_X)[0]);
                    std::nth_element(Hues.begin(), Hues.begin() + Hues.size() / 2, Hues.end());
                    Seen = Color_From_Hue(Hues[Hues.size() / 2]);
                }

                // Measure black defect area share and convert disc pixel area to diameter in millimeters
                cv::bitwise_and(Dark, Disc, Dark);
                Reading Slot_Reading;
                Slot_Reading.Station     = Station;
                Slot_Reading.Trigger     = Trigger;
                Slot_Reading.Slot        = Slot;
                Slot_Reading.Seen_Color  = Seen;
                Slot_Reading.Color_Conf  = static_cast<double>(Painted_Px) / Disc_Px;
                Slot_Reading.Black_Share = static_cast<double>(cv::countNonZero(Dark)) / Disc_Px;
                Slot_Reading.Defect_Seen = Slot_Reading.Black_Share >= Black_Min_Share;
                Slot_Reading.Diameter_Mm = 2.0 * std::sqrt(Disc_Px / 3.14159265358979) / Px_Per_Mm;
                return Slot_Reading;
            }

// Inspect all 8 buckets in a captured trigger image and return readings for occupied slots
std::vector<Reading> Analyze_Frame(const QImage& Img, int Station, int Trigger) {
                cv::Mat Bgr = To_Bgr(Img);
                std::vector<Reading> Readings;
                for (int Slot_Idx = 0; Slot_Idx < Slot_Count; Slot_Idx++)
                    if (auto Slot_Reading = Analyze_Slot(Bgr, Slot_Idx, Station, Trigger)) Readings.push_back(*Slot_Reading);
                return Readings;
            }

const char* Color_Names[]  = {"red", "orange", "yellow", "green", "unknown"};
const char* Defect_Names[] = {"none", "quarter", "half"};

struct Track {
                int                  Pipeline_Id;
                bool                 Truncated_Start;
                std::vector<Reading> Readings;
            };

struct Tracker {
                std::map<std::pair<int, int>, Track> Open;
                int                                  Next_Pipeline_Id = 1;
            };

struct Result {
                int                              Pipeline_Id, Station, First_Trigger, Frame_Count;
                bool                             Truncated_Start, Truncated_End;
                Color                            Final_Color;
                double                           Color_Conf;
                double                           Diameter_Mm;
                bool                             Defective;
                int                              Defect_Votes;
                double                           Defect_Conf;
                double                           Defect_Severity;
                std::vector<std::pair<int, int>> Frames;
            };

// Fuse up to 8 partial frame readings of a single tracked ball into one final verdict
Result Fuse_Track(const Track& Ball_Track, bool Truncated_End) {
                const Reading& First = Ball_Track.Readings.front();
                Result Verdict{};
                Verdict.Pipeline_Id     = Ball_Track.Pipeline_Id;
                Verdict.Station         = First.Station;
                Verdict.First_Trigger   = First.Trigger;
                Verdict.Frame_Count     = static_cast<int>(Ball_Track.Readings.size());
                Verdict.Truncated_Start = Ball_Track.Truncated_Start;
                Verdict.Truncated_End   = Truncated_End;

                // Accumulate color weights, diameter measurements, and defect votes across frames
                double Weight[4] = {0, 0, 0, 0}, Total_Weight = 0.0, Diameter_Sum = 0.0;
                for (const auto& Slot_Reading : Ball_Track.Readings) {
                    Diameter_Sum += Slot_Reading.Diameter_Mm;
                    if (Slot_Reading.Seen_Color != Unknown_Color) {
                        Weight[Slot_Reading.Seen_Color] += Slot_Reading.Color_Conf;
                        Total_Weight                    += Slot_Reading.Color_Conf;
                    }
                    if (Slot_Reading.Defect_Seen) Verdict.Defect_Votes++;
                    Verdict.Frames.emplace_back(Slot_Reading.Trigger, Slot_Reading.Slot + 1);
                    Verdict.Defect_Severity = std::max(Verdict.Defect_Severity, Slot_Reading.Black_Share);
                }
                Verdict.Diameter_Mm = Diameter_Sum / Verdict.Frame_Count;

                // Select the highest-confidence color and determine the final defect verdict
                Verdict.Final_Color = Unknown_Color;
                if (Total_Weight > 0.0) {
                    int Best            = static_cast<int>(std::max_element(Weight, Weight + 4) - Weight);
                    Verdict.Final_Color = static_cast<Color>(Best);
                    Verdict.Color_Conf  = Weight[Best] / Total_Weight;
                }
                Verdict.Defective     = Verdict.Defect_Votes >= Defect_Min_Votes;
                double Vote_Share     = static_cast<double>(Verdict.Defect_Votes) / Verdict.Frame_Count;
                Verdict.Defect_Conf   = Verdict.Defective ? Vote_Share : 1.0 - Vote_Share;
                return Verdict;
            }

// Append a slot reading to its matching ball track and return a fused verdict upon leaving slot 8
std::optional<Result> Add_Reading(Tracker& Ball_Tracker, const Reading& Slot_Reading) {
                int Key          = Slot_Reading.Trigger - Slot_Reading.Slot;
                auto& Ball_Track = Ball_Tracker.Open[{Slot_Reading.Station, Key}];
                if (Ball_Track.Readings.empty()) Ball_Track = Track{Ball_Tracker.Next_Pipeline_Id++, Slot_Reading.Slot != 0, {}};
                Ball_Track.Readings.push_back(Slot_Reading);

                if (Slot_Reading.Slot < Slot_Count - 1) return std::nullopt;
                Result Done = Fuse_Track(Ball_Track, false);
                Ball_Tracker.Open.erase({Slot_Reading.Station, Key});
                return Done;
            }

// Finalize and flush all tracks still remaining on the conveyor when the run ends
std::vector<Result> Flush_Tracks(Tracker& Ball_Tracker) {
                std::vector<Result> Results;
                for (const auto& Entry : Ball_Tracker.Open) Results.push_back(Fuse_Track(Entry.second, true));
                Ball_Tracker.Open.clear();
                return Results;
            }

// Write the CSV column header to the output log file
void Write_Log_Header(FILE* Log) {
                std::fprintf(Log, "Ball_Id,Station,Color,Color_Conf,Diameter_Mm,Defect,Defect_Votes,Frame_Count,"
                                  "Defect_Conf,Defect_Severity,First_Trigger,Truncated,Contributing_Frames\n");
            }

// Write a single ball's fused verdict row to the CSV file
void Write_Log_Row(FILE* Log, const Result& Verdict) {
                const char* Truncated_Label = Verdict.Truncated_Start ? (Verdict.Truncated_End ? "both" : "start") : (Verdict.Truncated_End ? "end" : "no");
                std::string Frames;
                for (const auto& Frame_Ref : Verdict.Frames)
                    Frames += (Frames.empty() ? "" : " ") + std::to_string(Frame_Ref.first) + "/" + std::to_string(Frame_Ref.second);
                std::fprintf(Log, "%d,%d,%s,%.2f,%.2f,%s,%d,%d,%.2f,%.2f,%d,%s,%s\n",
                             Verdict.Pipeline_Id, Verdict.Station, Color_Names[Verdict.Final_Color], Verdict.Color_Conf, Verdict.Diameter_Mm,
                             Verdict.Defective ? "defective" : "healthy", Verdict.Defect_Votes, Verdict.Frame_Count,
                             Verdict.Defect_Conf, Verdict.Defect_Severity, Verdict.First_Trigger, Truncated_Label, Frames.c_str());
            }

struct Fusion_Eval {
                int    Complete         = 0, Truncated    = 0, Lost_Balls       = 0;
                int    Color_Right      = 0, Color_Wrong  = 0, Color_Unreadable = 0;
                double Diam_Err_Sum     = 0.0, Diam_Err_Max = 0.0;
                int    Verdict_Total[3] = {0, 0, 0}, Verdict_Defective[3] = {0, 0, 0};
                int    Votes_Hist[3][Slot_Count + 1] = {};
            };

// Compare one complete 8-frame fused ball verdict against its true simulator properties
void Evaluate_Result(const Result& Verdict, const Ball& Truth_Ball, Fusion_Eval& Eval) {
                Eval.Complete++;
                if (Verdict.Final_Color == Unknown_Color)          Eval.Color_Unreadable++;
                else if (Verdict.Final_Color == Truth_Ball.Base_Color) Eval.Color_Right++;
                else                                               Eval.Color_Wrong++;
                double Diam_Err   = std::fabs(Verdict.Diameter_Mm - Truth_Ball.Diameter_Mm);
                Eval.Diam_Err_Sum += Diam_Err;
                Eval.Diam_Err_Max  = std::max(Eval.Diam_Err_Max, Diam_Err);
                Eval.Verdict_Total[Truth_Ball.Defect_Size]++;
                if (Verdict.Defective) Eval.Verdict_Defective[Truth_Ball.Defect_Size]++;
                Eval.Votes_Hist[Truth_Ball.Defect_Size][Verdict.Defect_Votes]++;
            }

// Print the summary table comparing fused verdicts against ground truth
void Print_Fusion_Summary(const Fusion_Eval& Eval) {
                std::printf("\n--- Fusion vs truth (balls with all 8 frames) ---\n");
                std::printf("Balls fused: %d complete, %d truncated, %d lost\n", Eval.Complete, Eval.Truncated, Eval.Lost_Balls);
                std::printf("Final color right: %d, wrong: %d, unreadable: %d\n", Eval.Color_Right, Eval.Color_Wrong, Eval.Color_Unreadable);
                std::printf("Final diameter error: mean %.3f mm, max %.3f mm\n", Eval.Diam_Err_Sum / std::max(1, Eval.Complete), Eval.Diam_Err_Max);
                for (int Defect_Idx = 0; Defect_Idx < 3; Defect_Idx++)
                    std::printf("Called defective: %d of %d %s balls\n", Eval.Verdict_Defective[Defect_Idx], Eval.Verdict_Total[Defect_Idx], Defect_Names[Defect_Idx]);
                std::printf("Frames flagged out of 8 (rows = true defect):\n  votes   ");
                for (int Votes = 0; Votes <= Slot_Count; Votes++) std::printf("%5d", Votes);
                std::printf("\n");
                for (int Defect_Idx = 0; Defect_Idx < 3; Defect_Idx++) {
                    std::printf("  %-8s", Defect_Names[Defect_Idx]);
                    for (int Votes = 0; Votes <= Slot_Count; Votes++) std::printf("%5d", Eval.Votes_Hist[Defect_Idx][Votes]);
                    std::printf("\n");
                }
            }

using Clock = std::chrono::steady_clock;

struct Run_Config {
                int    Stations      = 3;
                int    Workers       = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
                double Rate_Scale    = 1.0;
                int    Seconds       = Run_Seconds;
                int    Extra_Work_Ms = 0;
            };

struct Frame_Packet {
                int               Station;
                int               Trigger;
                Clock::time_point Trigger_Time;
                Clock::time_point Ready_Time;
                QImage            Image;
            };

struct Frame_Result {
                int                  Station, Trigger;
                Clock::time_point    Trigger_Time, Ready_Time;
                std::vector<Reading> Readings;
            };

template <typename Item_Type>
struct Bounded_Queue {
                std::mutex              Lock;
                std::condition_variable Not_Empty, Not_Full;
                std::deque<Item_Type>   Items;
                size_t                  Limit   = Queue_Limit;
                bool                    Closed  = false;
                size_t                  Peak    = 0;
                long                    Pushed  = 0;
                long                    Dropped = 0;
            };

// Push an item without blocking; drop and count the item if the queue is at capacity
template <typename Item_Type>
bool Try_Push(Bounded_Queue<Item_Type>& Queue, Item_Type Item) {
                {
                    std::lock_guard<std::mutex> Guard(Queue.Lock);
                    if (Queue.Items.size() >= Queue.Limit) {Queue.Dropped++; return false;}
                    Queue.Items.push_back(std::move(Item));
                    Queue.Pushed++;
                    Queue.Peak = std::max(Queue.Peak, Queue.Items.size());
                }
                Queue.Not_Empty.notify_one();
                return true;
            }

// Push an item and block if the queue is full until space becomes available
template <typename Item_Type>
bool Push_Wait(Bounded_Queue<Item_Type>& Queue, Item_Type Item) {
                {
                    std::unique_lock<std::mutex> Guard(Queue.Lock);
                    Queue.Not_Full.wait(Guard, [&Queue] {return Queue.Items.size() < Queue.Limit || Queue.Closed;});
                    if (Queue.Closed) return false;
                    Queue.Items.push_back(std::move(Item));
                    Queue.Pushed++;
                    Queue.Peak = std::max(Queue.Peak, Queue.Items.size());
                }
                Queue.Not_Empty.notify_one();
                return true;
            }

// Pop the oldest item from the queue, sleeping while empty until an item arrives or the queue closes
template <typename Item_Type>
std::optional<Item_Type> Pop(Bounded_Queue<Item_Type>& Queue) {
                std::optional<Item_Type> Item;
                {
                    std::unique_lock<std::mutex> Guard(Queue.Lock);
                    Queue.Not_Empty.wait(Guard, [&Queue] {return !Queue.Items.empty() || Queue.Closed;});
                    if (Queue.Items.empty()) return std::nullopt;
                    Item = std::move(Queue.Items.front());
                    Queue.Items.pop_front();
                }
                Queue.Not_Full.notify_one();
                return Item;
            }

// Mark the queue as closed and wake all waiting producer and consumer threads
template <typename Item_Type>
void Close_Queue(Bounded_Queue<Item_Type>& Queue) {
                {
                    std::lock_guard<std::mutex> Guard(Queue.Lock);
                    Queue.Closed = true;
                }
                Queue.Not_Empty.notify_all();
                Queue.Not_Full.notify_all();
            }

struct Station_Log {
                int                 Triggers_Made  = 0;
                long                Frames_Dropped = 0;
                double              Draw_Ms_Sum    = 0.0, Draw_Ms_Max = 0.0;
                std::map<int, Ball> Truth_By_Trigger;
            };

struct Station_Stats {
                long              Count        = 0;
                int               Last_Trigger = 0;
                long              Gaps         = 0;
                long              Out_Of_Order = 0;
                Clock::time_point First_Time, Last_Time;
            };

struct Worker_Info {
                long   Frames = 0;
                double Cpu_Ms = 0.0;
            };

struct Fusion_Stats {
                std::vector<Station_Stats> Stations;
                std::vector<double>        Latency_Ms;
                long                       Frames    = 0;
                size_t                     Open_Peak = 0;
            };

// Return the cumulative CPU time consumed by the calling thread in milliseconds
double Thread_Cpu_Ms() {
                timespec Cpu_Time;
                clock_gettime(CLOCK_THREAD_CPUTIME_ID, &Cpu_Time);
                return Cpu_Time.tv_sec * 1e3 + Cpu_Time.tv_nsec / 1e6;
            }

// Run an independent camera station thread that steps its conveyor and renders frames on a jittered timer
void Run_Station(int Station, double Rate_Hz, Bounded_Queue<Frame_Packet>& Frame_Queue, std::atomic<bool>& Stop, Station_Log& Log) {
                std::mt19937 Rng(Random_Seed + Station);
                Slots        Line{};
                int          Next_Id     = 1;
                const double Interval_Us = 1e6 / Rate_Hz;
                auto         Next_Time   = Clock::now();

                while (!Stop) {
                    // Sleep until the next jittered trigger timestamp
                    double Jitter = Random_Between(Rng, -Jitter_Share, Jitter_Share);
                    Next_Time += std::chrono::microseconds(static_cast<long long>(Interval_Us * (1.0 + Jitter)));
                    std::this_thread::sleep_until(Next_Time);
                    if (Stop) break;

                    // Advance the conveyor by one trigger and record ground truth
                    Log.Triggers_Made++;
                    auto Trigger_Time = Clock::now();
                    Trigger(Line, Rng, Next_Id);
                    if (Line[0]) Log.Truth_By_Trigger[Log.Triggers_Made] = *Line[0];

                    // Render the 8-bucket image and push it to the assigned analysis worker queue
                    QImage Image      = Draw_Frame(Line);
                    auto   Ready_Time = Clock::now();
                    double Draw_Ms    = std::chrono::duration<double, std::milli>(Ready_Time - Trigger_Time).count();
                    Log.Draw_Ms_Sum  += Draw_Ms;
                    Log.Draw_Ms_Max   = std::max(Log.Draw_Ms_Max, Draw_Ms);
                    if (!Try_Push(Frame_Queue, Frame_Packet{Station, Log.Triggers_Made, Trigger_Time, Ready_Time, std::move(Image)}))
                        Log.Frames_Dropped++;
                }
            }

// Run an analysis worker thread that pulls rendered frames, executes OpenCV inspection, and forwards readings
void Run_Analysis_Worker(Bounded_Queue<Frame_Packet>& In_Queue, Bounded_Queue<Frame_Result>& Out_Queue, Worker_Info& Info, int Extra_Work_Ms) {
                while (auto Packet = Pop(In_Queue)) {
                    double Cpu_Start              = Thread_Cpu_Ms();
                    std::vector<Reading> Readings = Analyze_Frame(Packet->Image, Packet->Station, Packet->Trigger);
                    Info.Cpu_Ms                  += Thread_Cpu_Ms() - Cpu_Start;
                    Info.Frames++;
                    if (Extra_Work_Ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(Extra_Work_Ms));
                    Push_Wait(Out_Queue, Frame_Result{Packet->Station, Packet->Trigger, Packet->Trigger_Time, Packet->Ready_Time, std::move(Readings)});
                }
            }

// Track trigger sequence continuity for a station and count any missing or out-of-order frames
void Check_Sequence(Station_Stats& Stats, int Trigger, Clock::time_point Trigger_Time) {
                if (Stats.Count == 0)                   Stats.First_Time = Trigger_Time;
                else if (Trigger <= Stats.Last_Trigger) Stats.Out_Of_Order++;
                else                                    Stats.Gaps += Trigger - Stats.Last_Trigger - 1;
                if (Stats.Count == 0 || Trigger > Stats.Last_Trigger) {Stats.Last_Trigger = Trigger; Stats.Last_Time = Trigger_Time;}
                Stats.Count++;
            }

// Run the single-owner fusion thread that associates slot readings into tracks and emits ball verdicts
void Run_Fusion(Bounded_Queue<Frame_Result>& In_Queue, Bounded_Queue<Result>& Out_Queue, Fusion_Stats& Stats, int Stations) {
                Tracker Ball_Tracker;
                Stats.Stations.assign(Stations, Station_Stats{});
                while (auto Frame = Pop(In_Queue)) {
                    Check_Sequence(Stats.Stations[Frame->Station], Frame->Trigger, Frame->Trigger_Time);
                    for (const auto& Slot_Reading : Frame->Readings)
                        if (auto Done = Add_Reading(Ball_Tracker, Slot_Reading)) Push_Wait(Out_Queue, std::move(*Done));
                    Stats.Latency_Ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - Frame->Ready_Time).count());
                    Stats.Frames++;
                    Stats.Open_Peak = std::max(Stats.Open_Peak, Ball_Tracker.Open.size());
                }
                for (auto& Verdict : Flush_Tracks(Ball_Tracker)) Push_Wait(Out_Queue, std::move(Verdict));
            }

// Run the dedicated output thread that writes finished ball verdicts to the CSV file
void Run_Output(Bounded_Queue<Result>& In_Queue, FILE* Log, std::vector<Result>& All) {
                while (auto Verdict = Pop(In_Queue)) {
                    Write_Log_Row(Log, *Verdict);
                    All.push_back(std::move(*Verdict));
                }
            }

// Verify all pipeline verdicts against each station's recorded ground truth
void Evaluate_Run(const std::vector<Result>& All, const std::vector<Station_Log>& Logs, Fusion_Eval& Eval) {
                size_t Spawned = 0;
                for (const auto& Station_Item : Logs) Spawned += Station_Item.Truth_By_Trigger.size();
                for (const auto& Verdict : All) {
                    const auto& Truth_Map = Logs[Verdict.Station].Truth_By_Trigger;
                    auto        Match     = Truth_Map.find(Verdict.First_Trigger);
                    const Ball* Truth     = (Match != Truth_Map.end()) ? &Match->second : nullptr;
                    if (!Truth) continue;
                    if (Verdict.Frame_Count == Slot_Count) Evaluate_Result(Verdict, *Truth, Eval);
                    else                                   Eval.Truncated++;
                }
                Eval.Lost_Balls = static_cast<int>(Spawned) - (Eval.Complete + Eval.Truncated);
            }

// Compute the value at a given percentile share (0.0 to 1.0) from a sorted vector
double Percentile(const std::vector<double>& Sorted, double Share) {return Sorted.empty() ? 0.0 : Sorted[static_cast<size_t>(Share * (Sorted.size() - 1) + 0.5)];}

// Run the multi-threaded pipeline benchmark, log results, and verify throughput and accuracy
int Run_Pipeline(const Run_Config& Config) {
                std::vector<Bounded_Queue<Frame_Packet>> Frame_Queues(Config.Workers);
                Bounded_Queue<Frame_Result>              Readings_Queue;
                Bounded_Queue<Result>                    Results_Queue;
                std::atomic<bool>                        Stop{false};
                std::vector<Station_Log>                 Logs(Config.Stations);
                std::vector<Worker_Info>                 Workers(Config.Workers);
                Fusion_Stats                             Fusion;
                std::vector<Result>                      All_Results;
                FILE*                                    Log_File = std::fopen("Results.csv", "w");
                Write_Log_Header(Log_File);

                std::printf("Run: %d stations, %d analysis worker(s), rates x%.1f, %d s, queue limit %zu, extra work %d ms\n",
                            Config.Stations, Config.Workers, Config.Rate_Scale, Config.Seconds, Queue_Limit, Config.Extra_Work_Ms);

                // Launch consumer threads from back to front before starting the camera stations
                QThread* Output = QThread::create(Run_Output, std::ref(Results_Queue), Log_File, std::ref(All_Results));
                QThread* Fuser  = QThread::create(Run_Fusion, std::ref(Readings_Queue), std::ref(Results_Queue), std::ref(Fusion), Config.Stations);
                Output->start();
                Fuser->start();
                std::vector<QThread*> Worker_Threads, Station_Threads;
                for (int Worker_Idx = 0; Worker_Idx < Config.Workers; Worker_Idx++) {
                    Worker_Threads.push_back(QThread::create(Run_Analysis_Worker, std::ref(Frame_Queues[Worker_Idx]), std::ref(Readings_Queue),
                                                             std::ref(Workers[Worker_Idx]), Config.Extra_Work_Ms));
                    Worker_Threads.back()->start();
                }
                auto Start = Clock::now();
                for (int Station_Idx = 0; Station_Idx < Config.Stations; Station_Idx++) {
                    Station_Threads.push_back(QThread::create(Run_Station, Station_Idx, Station_Rate[Station_Idx % 3] * Config.Rate_Scale,
                                                              std::ref(Frame_Queues[Station_Idx % Config.Workers]), std::ref(Stop), std::ref(Logs[Station_Idx])));
                    Station_Threads.back()->start();
                }

                // Run for the configured duration, then stop stations and drain all queues in stage order
                std::this_thread::sleep_for(std::chrono::seconds(Config.Seconds));
                Stop = true;
                for (QThread* Thread : Station_Threads) {Thread->wait(); delete Thread;}
                double Run_Seconds_Real = std::chrono::duration<double>(Clock::now() - Start).count();
                for (auto& Queue : Frame_Queues) Close_Queue(Queue);
                for (QThread* Thread : Worker_Threads) {Thread->wait(); delete Thread;}
                Close_Queue(Readings_Queue);
                Fuser->wait(); delete Fuser;
                Close_Queue(Results_Queue);
                Output->wait(); delete Output;
                std::fclose(Log_File);

                // Evaluate all verdicts against ground truth
                Fusion_Eval Eval;
                Evaluate_Run(All_Results, Logs, Eval);

                // Print per-station throughput, queue depth peaks, CPU utilization, and latency percentiles
                long Made = 0, Processed = 0, Gaps = 0, Order = 0, Dropped = 0;
                std::printf("\nStation  Set Hz  Measured Hz  Photos  Processed  Gaps  Out-of-order  Dropped  Draw ms mean/max\n");
                for (int Station_Idx = 0; Station_Idx < Config.Stations; Station_Idx++) {
                    const Station_Stats& Stats = Fusion.Stations[Station_Idx];
                    double Seconds             = std::chrono::duration<double>(Stats.Last_Time - Stats.First_Time).count();
                    double Hz                  = Seconds > 0.0 ? (Stats.Count - 1) / Seconds : 0.0;
                    std::printf("%-8d %-7.1f %-12.2f %-7d %-10ld %-5ld %-13ld %-8ld %5.1f / %.1f\n", Station_Idx, Station_Rate[Station_Idx % 3] * Config.Rate_Scale, Hz,
                                Logs[Station_Idx].Triggers_Made, Stats.Count, Stats.Gaps, Stats.Out_Of_Order, Logs[Station_Idx].Frames_Dropped,
                                Logs[Station_Idx].Draw_Ms_Sum / std::max(1, Logs[Station_Idx].Triggers_Made), Logs[Station_Idx].Draw_Ms_Max);
                    Made += Logs[Station_Idx].Triggers_Made; Processed += Stats.Count; Gaps += Stats.Gaps; Order += Stats.Out_Of_Order; Dropped += Logs[Station_Idx].Frames_Dropped;
                }
                std::printf("\nThroughput: %.1f frames/s offered, %.1f frames/s processed\n", Made / Run_Seconds_Real, Processed / Run_Seconds_Real);

                std::printf("Frame queues, peak of %zu:", Queue_Limit);
                size_t Frame_Peak = 0;
                for (auto& Queue : Frame_Queues) {std::printf(" %zu", Queue.Peak); Frame_Peak = std::max(Frame_Peak, Queue.Peak);}
                std::printf("   readings queue: %zu   results queue: %zu   most balls open at once: %zu\n",
                            Readings_Queue.Peak, Results_Queue.Peak, Fusion.Open_Peak);

                std::printf("Analysis CPU per frame, by worker (ms):");
                for (auto& Worker : Workers) std::printf(" %.2f", Worker.Cpu_Ms / std::max(1L, Worker.Frames));
                std::printf("   worker busy share:");
                for (auto& Worker : Workers) std::printf(" %.0f%%", 100.0 * Worker.Cpu_Ms / (Run_Seconds_Real * 1000.0));
                std::printf("\n");

                std::vector<double> Latencies = Fusion.Latency_Ms;
                std::sort(Latencies.begin(), Latencies.end());
                std::printf("Latency, image ready -> readings applied (ms): mean %.2f  p50 %.2f  p95 %.2f  p99 %.2f  max %.2f\n",
                            Latencies.empty() ? 0.0 : std::accumulate(Latencies.begin(), Latencies.end(), 0.0) / Latencies.size(),
                            Percentile(Latencies, 0.50), Percentile(Latencies, 0.95), Percentile(Latencies, 0.99), Latencies.empty() ? 0.0 : Latencies.back());

                std::printf("\nBalls in the log: %zu\n", All_Results.size());
                Print_Fusion_Summary(Eval);

                // Check pass/fail conditions across all pipeline requirements
                bool No_Drops    = (Dropped == 0 && Processed == Made);
                bool In_Order    = (Gaps == 0 && Order == 0);
                bool Queues_Ok   = (Frame_Peak < Queue_Limit);
                bool Balls_Ok    = (Eval.Lost_Balls == 0);
                bool Verdicts_Ok = (Eval.Color_Wrong == 0 && Eval.Verdict_Defective[0] == 0 &&
                                    Eval.Verdict_Defective[1] == Eval.Verdict_Total[1] && Eval.Verdict_Defective[2] == Eval.Verdict_Total[2]);
                std::printf("\nNo dropped frames (made %ld, processed %ld, dropped %ld): %s\n", Made, Processed, Dropped, No_Drops ? "PASS" : "FAIL");
                std::printf("No gaps or out-of-order frames: %s\n", In_Order ? "PASS" : "FAIL");
                std::printf("Frame queues never full: %s\n", Queues_Ok ? "PASS" : "FAIL");
                std::printf("No lost balls: %s\n", Balls_Ok ? "PASS" : "FAIL");
                std::printf("Every complete ball judged right (color, defect): %s\n", Verdicts_Ok ? "PASS" : "FAIL");
                return (No_Drops && In_Order && Queues_Ok && Balls_Ok && Verdicts_Ok) ? 0 : 1;
            }

// Parse optional command-line overrides and launch the multi-threaded conveyor pipeline
int main(int argc, char** argv) {
                cv::setNumThreads(1);
                Run_Config Config;
                if (argc > 1) Config.Stations = std::max(1, std::atoi(argv[1]));
                if (argc > 2 && std::atoi(argv[2]) > 0) Config.Workers = std::atoi(argv[2]);
                if (argc > 3) Config.Rate_Scale    = std::atof(argv[3]);
                if (argc > 4) Config.Seconds       = std::atoi(argv[4]);
                if (argc > 5) Config.Extra_Work_Ms = std::atoi(argv[5]);
                return Run_Pipeline(Config);
            }
