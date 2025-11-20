import rosbag
import os
from rosbag import Bag


class Base(object):  # Inherit from `object` to ensure new-style class
    def __init__(self, bagfile):
        self.bag = rosbag.Bag(bagfile, 'r')
        self.bag_name = bagfile
        self.base_output = 'output/'
        self.output_folder = ''
        pass

    def create_output_folder(self, name=None):
        folder_name = name if name else os.path.splitext(os.path.basename(self.bag_name))[0]
        path = os.path.join(self.base_output, folder_name)
        if not os.path.exists(path):
            os.makedirs(path)
            self.output_folder = path
        else:
            self.output_folder = path


class VideoFromBag(Base):
    def __init__(self, bagfile, append_header=True, header_path='overlay.h265'):
        super(VideoFromBag, self).__init__(bagfile)
        self.append_header = append_header
        self.header_path = header_path

    def _get_start_bytes(self):
        res = b''
        if self.append_header:
            with open(self.header_path, 'rb') as f:
                res = f.read()[:200]
        return res

    def _setup_res_dict(self, topics):
        res = dict()
        for topic in topics:
            res[topic] = self._get_start_bytes()
        return res

    def get_videos(self, topics):
        res = self._setup_res_dict(topics)
        for topic, msg, t in self.bag.read_messages(topics=topics):
            res[topic] += msg.data
        return res

    def save_videos(self, topics):
        self.create_output_folder()
        videos = self.get_videos(topics)
        for key in videos.keys():
            if len(videos[key]) > 200:
                file_path = os.path.join(self.output_folder, '{}.mp4'.format(key[1:]))
                with open(file_path, 'wb') as f:
                    f.write(videos[key])


vb = VideoFromBag('/home/usr/lidar2camera_board/data/2024-05-31-16-15-54.bag')
vb.save_videos(['/Camera_4'])
