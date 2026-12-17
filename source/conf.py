# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- Path setup --------------------------------------------------------------
import os
import sys

sys.path.insert(0, os.path.abspath('..'))

# -- Project information -----------------------------------------------------
project = 'RoboManipal — KARMA (RoboCup SML 2026)'
copyright = '2025-2026, Team RoboManipal'
author = 'Team RoboManipal'
release = '2026'

# -- General configuration ---------------------------------------------------
extensions = [
    'myst_parser',
    'sphinx_design',
    'sphinxcontrib.mermaid',
    'sphinx_copybutton',
]

myst_enable_extensions = [
    'colon_fence',
    'dollarmath',
    'amsmath',
    'deflist',
    'fieldlist',
    'html_admonition',
    'html_image',
    'substitution',
]

myst_heading_anchors = 3

source_suffix = {
    '.rst': 'restructuredtext',
    '.md': 'markdown',
}

templates_path = ['_templates']
exclude_patterns = []

# -- Options for HTML output -------------------------------------------------
html_theme = 'pydata_sphinx_theme'
html_title = 'RoboManipal — KARMA | RoboCup SML 2026'
html_baseurl = 'https://docs.robomanipal.com/'
html_favicon = '_static/logo.png'
html_show_sourcelink = False

html_context = {
    'default_mode': 'light',
}

html_sidebars = {
    'index': [],
}

html_theme_options = {
    'logo': {
        'image_light': '_static/logo.png',
        'image_dark': '_static/logo.png',
        'text': 'ROBOMANIPAL',
        'link': 'https://robomanipal.com',
        'alt_text': 'RoboManipal Main Website',
    },
    'navbar_align': 'left',
    'header_links_before_dropdown': 6,
    'navbar_start': ['navbar-logo'],
    'navbar_center': ['navbar-nav'],
    'navbar_persistent': ['search-button-field'],
    'navbar_end': ['theme-switcher', 'navbar-icon-links'],
    'secondary_sidebar_items': ['page-toc'],
    'show_nav_level': 2,
    'navigation_depth': 3,
    'collapse_navigation': False,
    'show_toc_level': 2,
    'show_prev_next': True,
    'back_to_top_button': True,
    'search_bar_text': 'Search KARMA docs...',
    'icon_links': [
        {
            'name': 'GitHub Repository',
            'url': 'https://github.com/Team-RoboManipal-RoboCup/docs',
            'icon': 'fa-brands fa-github',
            'type': 'fontawesome',
        },
        {
            'name': 'RoboCup SML',
            'url': 'https://github.com/robocup-sml',
            'icon': 'fa-solid fa-robot',
            'type': 'fontawesome',
        },
    ],
}

html_static_path = ['_static']
html_css_files = [
    'custom.css',
]

mermaid_init_js = "mermaid.initialize({startOnLoad:true, theme:'neutral', securityLevel:'loose'});"
